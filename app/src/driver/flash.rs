//! STM32H563 双物理 Bank 运行态 OTA Flash 驱动

use boot_meta::crc32::Crc32;
use boot_meta::h5_flash;
use boot_meta::layout::{
    APP_SLOT_OFFSET, APP_SLOT_SIZE, FLASH_WRITE_SIZE, INACTIVE_SLOT_ADDR, META_SECTOR_INDEX,
    PhysBank, SECTOR_SIZE,
};
use boot_meta::meta::{BootFlash, FlashError};
use embassy_stm32::pac;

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
    fn erase_physical_sector(bank: PhysBank, sector_in_bank: u8) -> Result<(), FlashError> {
        let res = h5_flash::erase_physical_sector(bank, sector_in_bank);
        invalidate_icache();
        res
    }

    fn program_quadword(cpu_addr: u32, quadword: &[u8; FLASH_WRITE_SIZE]) -> Result<(), FlashError> {
        let res = h5_flash::program_quadword(cpu_addr, quadword);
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
        h5_flash::banks_swapped()
    }

    fn read_checked(&self, cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError> {
        h5_flash::read_checked(cpu_addr, buf)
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
