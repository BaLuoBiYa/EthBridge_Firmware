//! STM32H563 双物理 Bank 运行态 OTA Flash 驱动

use core::{ptr::{read_volatile, write_volatile}, sync::atomic::{AtomicBool, Ordering, fence}};

use boot_meta::crc32::Crc32;
use boot_meta::layout::{
    APP_SLOT_OFFSET, APP_SLOT_SIZE, FLASH_WRITE_SIZE, INACTIVE_SLOT_ADDR, META_SECTOR_INDEX,
    PhysBank, SECTOR_SIZE,
};
use boot_meta::meta::{BootFlash, FlashError};
use cortex_m_rt::exception;
use embassy_stm32::pac::{self, flash::vals::{NscrBksel, OptcrSwapBank}};

/// Flash 双比特 ECC 故障锁存标志（由 `NonMaskableInt` 置位）
static ECC_FAULT: AtomicBool = AtomicBool::new(false);

/// 拦截 STM32H5 Flash 双比特 ECC 错误引发的 NMI，防止读取断电半写区死锁
#[exception]
unsafe fn NonMaskableInt() {
    if pac::FLASH.eccdetr().read().eccd() {
        pac::FLASH.eccdetr().modify(|w| w.set_eccd(true));
        ECC_FAULT.store(true, Ordering::Release);
    }
}

#[inline]
fn with_ecc_guard<T>(f: impl FnOnce() -> T) -> Result<T, ()> {
    if pac::FLASH.eccdetr().read().eccd() {
        pac::FLASH.eccdetr().modify(|w| w.set_eccd(true));
    }
    ECC_FAULT.store(false, Ordering::Release);
    cortex_m::asm::dsb();
    cortex_m::asm::isb();

    let out = f();

    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    let failed = ECC_FAULT.swap(false, Ordering::AcqRel) || pac::FLASH.eccdetr().read().eccd();
    if failed {
        pac::FLASH.eccdetr().modify(|w| w.set_eccd(true));
        Err(())
    } else {
        Ok(out)
    }
}

/// 失效 AHB ICACHE，确保 Flash 擦写后的后续读取可见最新内容
#[inline]
fn invalidate_icache() {
    while pac::ICACHE.sr().read().busyf() {}
    pac::ICACHE.cr().modify(|w| w.set_cacheinv(true));
    while pac::ICACHE.sr().read().busyf() {}
}

/// STM32H563 运行态双 Bank Flash 驱动
pub struct OtaFlash;

impl OtaFlash {
    fn wait_ready() -> Result<(), FlashError> {
        loop {
            let sr = pac::FLASH.nssr().read();
            if !sr.bsy() && !sr.wbne() && !sr.dbne() {
                if sr.wrperr()
                    || sr.pgserr()
                    || sr.strberr()
                    || sr.incerr()
                    || sr.obkerr()
                    || sr.obkwerr()
                {
                    return Err(FlashError::Program);
                }
                return Ok(());
            }
        }
    }

    fn clear_flags() {
        pac::FLASH.nsccr().write(|w| {
            w.set_clr_eop(true);
            w.set_clr_wrperr(true);
            w.set_clr_pgserr(true);
            w.set_clr_strberr(true);
            w.set_clr_incerr(true);
            w.set_clr_obkerr(true);
            w.set_clr_obkwerr(true);
            w.set_clr_optchangeerr(true);
        });
    }

    fn unlock() {
        while pac::FLASH.nssr().read().bsy() {}
        if pac::FLASH.nscr().read().lock() {
            pac::FLASH.nskeyr().write_value(0x4567_0123);
            pac::FLASH.nskeyr().write_value(0xCDEF_89AB);
        }
    }

    fn lock() {
        pac::FLASH.nscr().modify(|w| w.set_lock(true));
    }

    fn erase_physical_sector(bank: PhysBank, sector_in_bank: u8) -> Result<(), FlashError> {
        Self::unlock();
        let res = (|| {
            Self::wait_ready()?;
            Self::clear_flags();

            let bksel = match bank {
                PhysBank::Bank1 => NscrBksel::B_0X0,
                PhysBank::Bank2 => NscrBksel::B_0X1,
            };
            pac::FLASH.nscr().modify(|w| {
                w.set_bksel(bksel);
                w.set_snb(sector_in_bank);
                w.set_ser(true);
            });
            pac::FLASH.nscr().modify(|w| w.set_strt(true));
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
            fence(Ordering::SeqCst);

            let r = Self::wait_ready();
            pac::FLASH.nscr().modify(|w| w.set_ser(false));
            Self::clear_flags();
            r
        })();
        Self::lock();
        invalidate_icache();
        res
    }

    fn program_quadword(cpu_addr: u32, quadword: &[u8; FLASH_WRITE_SIZE]) -> Result<(), FlashError> {
        if (cpu_addr as usize) % FLASH_WRITE_SIZE != 0 {
            return Err(FlashError::Program);
        }
        Self::unlock();
        let res = (|| {
            Self::wait_ready()?;
            Self::clear_flags();

            pac::FLASH.nscr().modify(|w| w.set_pg(true));
            cortex_m::asm::dsb();
            cortex_m::asm::isb();

            for i in 0..4usize {
                let word = u32::from_le_bytes([
                    quadword[i * 4],
                    quadword[i * 4 + 1],
                    quadword[i * 4 + 2],
                    quadword[i * 4 + 3],
                ]);
                unsafe {
                    write_volatile((cpu_addr as *mut u32).add(i), word);
                }
            }

            cortex_m::asm::dsb();
            cortex_m::asm::isb();
            fence(Ordering::SeqCst);

            let r = Self::wait_ready();
            pac::FLASH.nscr().modify(|w| w.set_pg(false));
            Self::clear_flags();
            r
        })();
        Self::lock();
        invalidate_icache();
        res
    }

    /// 擦除非激活 Bank App 槽内的单个 8 KiB 扇区（强约束仅允许 Sector 3..=63）
    pub fn erase_inactive_sector(&mut self, sector_in_bank: u8) -> Result<(), FlashError> {
        let min_sector = (APP_SLOT_OFFSET / SECTOR_SIZE) as u8;
        if sector_in_bank < min_sector || sector_in_bank >= 64 {
            return Err(FlashError::Program);
        }
        Self::erase_physical_sector(PhysBank::inactive(self.swapped()), sector_in_bank)
    }

    /// 从非激活槽相对偏移 `offset` 处安全读取字节
    pub fn read_inactive(&self, offset: u32, buf: &mut [u8]) -> Result<(), FlashError> {
        let end = offset.checked_add(buf.len() as u32).ok_or(FlashError::Program)?;
        if end > APP_SLOT_SIZE {
            return Err(FlashError::Program);
        }
        self.read_checked(INACTIVE_SLOT_ADDR + offset, buf)
    }

    /// 向非激活槽 16B 对齐相对偏移 `offset` 写入一个 128-bit 四字
    pub fn write_inactive_quadword(
        &mut self,
        offset: u32,
        data: &[u8; FLASH_WRITE_SIZE],
    ) -> Result<(), FlashError> {
        let end = offset
            .checked_add(FLASH_WRITE_SIZE as u32)
            .ok_or(FlashError::Program)?;
        if (offset as usize) % FLASH_WRITE_SIZE != 0 || end > APP_SLOT_SIZE {
            return Err(FlashError::Program);
        }
        self.write_quadword(INACTIVE_SLOT_ADDR + offset, data)
    }

    /// 流式计算非激活槽 `[offset .. offset + len)` 的标准 IEEE CRC32
    pub fn crc32_inactive(&self, offset: u32, len: u32) -> Result<u32, FlashError> {
        let end = offset.checked_add(len).ok_or(FlashError::Program)?;
        if end > APP_SLOT_SIZE {
            return Err(FlashError::Program);
        }
        let mut crc = Crc32::new();
        let mut chunk = [0u8; 256];
        let mut pos = 0u32;
        while pos < len {
            let n = (len - pos).min(chunk.len() as u32) as usize;
            self.read_checked(INACTIVE_SLOT_ADDR + offset + pos, &mut chunk[..n])?;
            crc.update(&chunk[..n]);
            pos += n as u32;
        }
        Ok(crc.finalize())
    }
}

impl BootFlash for OtaFlash {
    #[inline]
    fn swapped(&self) -> bool {
        pac::FLASH.optcr().read().swap_bank() == OptcrSwapBank::B_0X1
    }

    fn read_checked(&self, cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError> {
        with_ecc_guard(|| {
            for (i, dst) in buf.iter_mut().enumerate() {
                *dst = unsafe { read_volatile((cpu_addr + i as u32) as *const u8) };
            }
        })
        .map_err(|()| FlashError::Ecc)
    }

    fn write_quadword(
        &mut self,
        cpu_addr: u32,
        data: &[u8; FLASH_WRITE_SIZE],
    ) -> Result<(), FlashError> {
        Self::program_quadword(cpu_addr, data)
    }

    fn erase_meta_sector(&mut self, bank: PhysBank) -> Result<(), FlashError> {
        Self::erase_physical_sector(bank, META_SECTOR_INDEX)
    }
}
