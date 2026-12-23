//! STM32H563 共享底层 Flash 驱动（含双比特 ECC NMI 容错、扇区擦除与 16B 四字编程）

use core::{
    ptr::{read_volatile, write_volatile},
    sync::atomic::{AtomicBool, Ordering, fence},
};

use cortex_m_rt::exception;
use stm32_metapac as pac;
use stm32_metapac::flash::vals::{NscrBksel, OptcrSwapBank};

use crate::layout::{FLASH_WRITE_SIZE, PhysBank};
use crate::meta::FlashError;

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
pub fn with_ecc_guard<T>(f: impl FnOnce() -> T) -> Result<T, ()> {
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

#[inline]
pub fn banks_swapped() -> bool {
    pac::FLASH.optcr().read().swap_bank() == OptcrSwapBank::B_0X1
}

pub fn wait_ready() -> Result<(), FlashError> {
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

pub fn clear_flags() {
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

pub fn read_checked(cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError> {
    with_ecc_guard(|| {
        for (i, dst) in buf.iter_mut().enumerate() {
            *dst = unsafe { read_volatile((cpu_addr + i as u32) as *const u8) };
        }
    })
    .map_err(|()| FlashError::Ecc)
}

pub fn erase_physical_sector(bank: PhysBank, sector_in_bank: u8) -> Result<(), FlashError> {
    unlock();
    let res = (|| {
        wait_ready()?;
        clear_flags();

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

        let r = wait_ready();
        pac::FLASH.nscr().modify(|w| w.set_ser(false));
        clear_flags();
        r
    })();
    lock();
    res
}

pub fn program_quadword(cpu_addr: u32, quadword: &[u8; FLASH_WRITE_SIZE]) -> Result<(), FlashError> {
    if (cpu_addr as usize) % FLASH_WRITE_SIZE != 0 {
        return Err(FlashError::Program);
    }
    unlock();
    let res = (|| {
        wait_ready()?;
        clear_flags();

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

        let r = wait_ready();
        pac::FLASH.nscr().modify(|w| w.set_pg(false));
        clear_flags();
        r
    })();
    lock();
    res
}
