//! 极简 16 字节统一固件镜像头 (`ImageHeader`) 与完整性校验

use crate::crc32::{Crc32, ieee_crc32};
use crate::layout::{
    APP_MAX_IMAGE_SIZE, APP_VECTOR_ADDR, FLASH_WRITE_SIZE, HEADER_AREA_SIZE, SRAM_END, SRAM_START,
};
use crate::meta::BootFlash;

/// 镜像头魔数 `"MBIH"` (LE)
pub const IMAGE_MAGIC: u32 = 0x4842_494D;
/// 镜像头长度：16 字节（恰好 1 个 STM32H5 128-bit Flash 四字）
pub const IMAGE_HEADER_SIZE: usize = 16;

/// 位于 App 槽偏移 `+0x0000` 处的 16 字节固件镜像头
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[repr(C, align(16))]
pub struct ImageHeader {
    pub magic: u32,
    pub image_size: u32,
    pub image_crc32: u32,
    pub hdr_crc32: u32,
}

const _: () = assert!(core::mem::size_of::<ImageHeader>() == IMAGE_HEADER_SIZE);

impl ImageHeader {
    pub fn new(image_size: u32, image_crc32: u32) -> Self {
        let mut hdr = Self {
            magic: IMAGE_MAGIC,
            image_size,
            image_crc32,
            hdr_crc32: 0,
        };
        let raw = hdr.to_bytes();
        hdr.hdr_crc32 = ieee_crc32(&raw[..12]);
        hdr
    }

    pub fn to_bytes(&self) -> [u8; IMAGE_HEADER_SIZE] {
        let mut out = [0u8; IMAGE_HEADER_SIZE];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..8].copy_from_slice(&self.image_size.to_le_bytes());
        out[8..12].copy_from_slice(&self.image_crc32.to_le_bytes());
        out[12..16].copy_from_slice(&self.hdr_crc32.to_le_bytes());
        out
    }

    pub fn parse(raw: &[u8; IMAGE_HEADER_SIZE]) -> Option<Self> {
        let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if magic != IMAGE_MAGIC {
            return None;
        }
        let hdr_crc32 = u32::from_le_bytes([raw[12], raw[13], raw[14], raw[15]]);
        if ieee_crc32(&raw[..12]) != hdr_crc32 {
            return None;
        }
        let image_size = u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
        if image_size == 0
            || image_size > APP_MAX_IMAGE_SIZE
            || (image_size as usize) % FLASH_WRITE_SIZE != 0
        {
            return None;
        }
        Some(Self {
            magic,
            image_size,
            image_crc32: u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]),
            hdr_crc32,
        })
    }
}

/// 通过完整校验后的固件入口信息
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct ValidatedImage {
    pub initial_msp: u32,
    pub reset_handler: u32,
}

/// 对指定 CPU 映射窗口（激活侧 `0x0800_6000` 或非激活侧 `0x0808_6000`）执行完整镜像校验
pub fn validate_slot_image<F: BootFlash>(flash: &F, slot_cpu_addr: u32) -> Option<ValidatedImage> {
    let mut hdr_buf = [0u8; IMAGE_HEADER_SIZE];
    flash.read_checked(slot_cpu_addr, &mut hdr_buf).ok()?;
    let hdr = ImageHeader::parse(&hdr_buf)?;

    let vec_addr = slot_cpu_addr + HEADER_AREA_SIZE;
    let mut vec_buf = [0u8; 8];
    flash.read_checked(vec_addr, &mut vec_buf).ok()?;

    let initial_msp = u32::from_le_bytes([vec_buf[0], vec_buf[1], vec_buf[2], vec_buf[3]]);
    let reset_handler = u32::from_le_bytes([vec_buf[4], vec_buf[5], vec_buf[6], vec_buf[7]]);

    if initial_msp < SRAM_START || initial_msp > SRAM_END || (initial_msp & 0x7) != 0 {
        return None;
    }
    let entry = reset_handler & !1;
    if (reset_handler & 1) == 0
        || entry < APP_VECTOR_ADDR
        || entry >= APP_VECTOR_ADDR.saturating_add(hdr.image_size)
    {
        return None;
    }

    // 流式计算固件载荷 IEEE CRC32（同时覆盖全区 ECC 故障检测）
    let mut crc = Crc32::new();
    let mut chunk = [0u8; 128];
    let mut off = 0u32;
    while off < hdr.image_size {
        let n = (hdr.image_size - off).min(chunk.len() as u32) as usize;
        flash.read_checked(vec_addr + off, &mut chunk[..n]).ok()?;
        crc.update(&chunk[..n]);
        off += n as u32;
    }

    if crc.finalize() != hdr.image_crc32 {
        return None;
    }

    Some(ValidatedImage {
        initial_msp,
        reset_handler,
    })
}
