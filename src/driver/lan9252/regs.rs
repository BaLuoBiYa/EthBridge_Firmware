//! LAN9252 芯片专有 SQI 指令、系统级 CSR 地址/位掩码及错误类型

#![allow(dead_code)]

use embassy_stm32::ospi::OspiError;

// SQI 串行命令字
pub(super) const CMD_SERIAL_WRITE: u32 = 0x02;
pub(super) const CMD_FAST_READ: u32 = 0x0B;
pub(super) const CMD_ENABLE_SQI: u32 = 0x38;
pub(super) const CMD_RESET_SQI: u32 = 0xFF;

pub(super) const BYTE_TEST_MAGIC: u32 = 0x8765_4321;
pub(super) const POLL_SPIN_LIMIT: u32 = 10_000;

/// LAN9252 系统级控制与状态寄存器 (System CSR, `0x0000..0x0314`)
pub mod csr {
    pub const PRAM_RD_FIFO: u16 = 0x0000;
    pub const PRAM_WR_FIFO: u16 = 0x0020;

    pub const ID_REV: u16 = 0x0050;
    pub const IRQ_CFG: u16 = 0x0054;
    pub const INT_STS: u16 = 0x0058;
    pub const INT_EN: u16 = 0x005C;
    pub const BYTE_TEST: u16 = 0x0064;
    pub const HW_CFG: u16 = 0x0074;
    pub const FREE_RUN: u16 = 0x009C;
    pub const RESET_CTL: u16 = 0x01F8;

    pub const ECAT_CSR_DATA: u16 = 0x0300;
    pub const ECAT_CSR_CMD: u16 = 0x0304;
    pub const ECAT_PRAM_RD_ADDR_LEN: u16 = 0x0308;
    pub const ECAT_PRAM_RD_CMD: u16 = 0x030C;
    pub const ECAT_PRAM_WR_ADDR_LEN: u16 = 0x0310;
    pub const ECAT_PRAM_WR_CMD: u16 = 0x0314;

    // HW_CFG 位定义
    pub const HW_CFG_READY: u32 = 1 << 27;

    // IRQ_CFG 位定义
    pub const IRQ_EN: u32 = 1 << 8;
    pub const IRQ_POL_HIGH: u32 = 1 << 4;
    pub const IRQ_TYPE_PUSHPULL: u32 = 1 << 0;

    // INT_EN / INT_STS 位定义
    pub const INT_SW: u32 = 1 << 31;
    pub const INT_READY: u32 = 1 << 30;
    pub const INT_ECAT: u32 = 1 << 0;

    // RESET_CTL 位定义
    pub const RESET_ETHERCAT: u32 = 1 << 6;
    pub const RESET_DIGITAL: u32 = 1 << 0;

    // ECAT_CSR_CMD 位定义
    pub const CSR_BUSY: u32 = 1 << 31;
    pub const CSR_READ: u32 = 1 << 30;

    // ECAT_PRAM_RD_CMD / ECAT_PRAM_WR_CMD 位定义
    pub const PRAM_BUSY: u32 = 1 << 31;
    pub const PRAM_ABORT: u32 = 1 << 30;
    pub const PRAM_AVAIL: u32 = 1 << 0;
}

/// LAN9252 驱动错误类型
#[derive(Debug, defmt::Format)]
pub enum Error {
    /// OCTOSPI 外设底层传输错误
    Ospi(OspiError),
    /// 复位后 BYTE_TEST 校验失败（常见于外部 EEPROM 未烧录有效 SII 配置）
    ByteTestFailed(u32),
    /// 等待 HW_CFG.READY 置位超时
    NotReadyTimeout(u32),
    /// 芯片 ID 非预期的 0x9252
    UnexpectedChipId(u32),
    /// 25 MHz 自由运行计数器未计数
    FreeRunNotTicking,
    /// ESC 间接寄存器或 PRAM FIFO 状态轮询超时
    BusyTimeout,
    /// 寄存器、PRAM 地址或 SyncManager 索引越界
    InvalidAddress,
}

impl From<OspiError> for Error {
    fn from(e: OspiError) -> Self {
        Self::Ospi(e)
    }
}

/// LAN9252 芯片与 ESC 核心探测信息
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct Lan9252Info {
    pub chip_id: u16,
    pub chip_rev: u16,
    pub hw_cfg: u32,
    pub esc_type: u8,
    pub esc_rev: u8,
    pub esc_build: u16,
    pub free_run_delta_10ms: u32,
}
