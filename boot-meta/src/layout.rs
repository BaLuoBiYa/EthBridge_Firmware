//! STM32H563RGT6 双物理 Bank (`SWAP_BANK`) 对称 Flash 分区与地址映射定义

/// Flash 逻辑起始地址
pub const FLASH_BASE: u32 = 0x0800_0000;
/// 单个物理 Bank 容量 (512 KiB)
pub const BANK_SIZE: u32 = 512 * 1024;
/// 非激活 Bank 映射基址 (`0x0808_0000`)
pub const INACTIVE_BANK_BASE: u32 = FLASH_BASE + BANK_SIZE;

/// STM32H5 扇区擦除粒度 (8 KiB)
pub const SECTOR_SIZE: u32 = 8 * 1024;
/// STM32H5 Flash 最小写入粒度 (16 字节 / 128-bit 四字 + ECC)
pub const FLASH_WRITE_SIZE: usize = 16;

/// Bootloader 在各自 Bank 内的偏移与预留容量 (16 KiB, Sector 0..=1)
pub const BOOTLOADER_OFFSET: u32 = 0x0000_0000;
pub const BOOTLOADER_SIZE: u32 = 16 * 1024;
pub const BOOTLOADER_SECTORS: u8 = 2;

/// 元数据扇区在各自物理 Bank 内的偏移与扇区号 (8 KiB, Sector 2)
pub const META_OFFSET: u32 = 0x0000_4000;
pub const META_SECTOR_INDEX: u8 = 2;
pub const META_SECTOR_SIZE: u32 = SECTOR_SIZE;

/// App 固件槽在各自 Bank 内的偏移与总容量 (488 KiB, Sector 3..=63)
pub const APP_SLOT_OFFSET: u32 = 0x0000_6000;
pub const APP_SLOT_SIZE: u32 = 488 * 1024;

/// 槽位前缀镜像头区域大小 (1 KiB，保证向量表 1 KiB 对齐满足 Cortex-M33 VTOR 要求)
pub const HEADER_AREA_SIZE: u32 = 0x0400;
/// 单个 App 固件最大有效载荷字节数 (487 KiB)
pub const APP_MAX_IMAGE_SIZE: u32 = APP_SLOT_SIZE - HEADER_AREA_SIZE;

/// 激活 Bank 映射到 CPU 的槽位与统一向量表地址 (`0x0800_6000` / `0x0800_6400`)
pub const ACTIVE_SLOT_ADDR: u32 = FLASH_BASE + APP_SLOT_OFFSET;
pub const APP_VECTOR_ADDR: u32 = ACTIVE_SLOT_ADDR + HEADER_AREA_SIZE;

/// 非激活 Bank 映射到 CPU 的槽位与向量表窗口地址 (`0x0808_6000` / `0x0808_6400`)
pub const INACTIVE_SLOT_ADDR: u32 = INACTIVE_BANK_BASE + APP_SLOT_OFFSET;
pub const INACTIVE_VECTOR_ADDR: u32 = INACTIVE_SLOT_ADDR + HEADER_AREA_SIZE;

/// STM32H563 内部 SRAM 合法地址区间 (640 KiB: SRAM1+SRAM2+SRAM3)
pub const SRAM_START: u32 = 0x2000_0000;
pub const SRAM_END: u32 = 0x200A_0000;

/// OTA 试运行默认最大尝试次数
pub const DEFAULT_MAX_TRIALS: u8 = 3;
/// OTA 试运行默认硬件 IWDG 看门狗超时 (毫秒)
pub const DEFAULT_TRIAL_WDG_MS: u32 = 8_000;

/// STM32H5 物理 Flash Bank 标识（不受 `SWAP_BANK` 逻辑映射翻转影响）
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum PhysBank {
    Bank1 = 0,
    Bank2 = 1,
}

impl PhysBank {
    #[inline]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Bank1),
            1 => Some(Self::Bank2),
            _ => None,
        }
    }

    #[inline]
    pub const fn other(self) -> Self {
        match self {
            Self::Bank1 => Self::Bank2,
            Self::Bank2 => Self::Bank1,
        }
    }

    /// 根据当前硬件 `OPTCR.SWAP_BANK` 状态，返回当前映射到 `0x0800_0000` 的物理 Bank
    #[inline]
    pub const fn active(swapped: bool) -> Self {
        if swapped { Self::Bank2 } else { Self::Bank1 }
    }

    /// 根据当前硬件 `OPTCR.SWAP_BANK` 状态，返回当前映射到 `0x0808_0000` 的物理 Bank
    #[inline]
    pub const fn inactive(swapped: bool) -> Self {
        Self::active(swapped).other()
    }

    /// 计算将本物理 Bank 映射到 `0x0800_0000` 所需的 `SWAP_BANK` 位值
    #[inline]
    pub const fn requires_swap(self) -> bool {
        matches!(self, Self::Bank2)
    }

    /// 将 `(物理 Bank, Bank 内相对偏移)` 换算为当前 CPU 总线逻辑地址
    #[inline]
    pub const fn cpu_addr(self, bank_offset: u32, swapped: bool) -> u32 {
        let is_mapped_low = matches!(
            (self, swapped),
            (Self::Bank1, false) | (Self::Bank2, true)
        );
        let base = if is_mapped_low {
            FLASH_BASE
        } else {
            INACTIVE_BANK_BASE
        };
        base + bank_offset
    }
}
