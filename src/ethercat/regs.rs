//! ETG.1000 EtherCAT 从站控制器 (ESC) 标准寄存器表与协议数据结构

#![allow(dead_code)]

// 标准 ESC Core 寄存器地址 (0x0000..0x0FFF)
pub const TYPE: u16 = 0x0000;
pub const REVISION: u16 = 0x0001;
pub const BUILD: u16 = 0x0002;
pub const STATION_ADDR: u16 = 0x0010;
pub const STATION_ALIAS: u16 = 0x0012;
pub const DL_STATUS: u16 = 0x0110;
pub const AL_CONTROL: u16 = 0x0120;
pub const AL_STATUS: u16 = 0x0130;
pub const AL_STATUS_CODE: u16 = 0x0134;
pub const PDI_CONTROL: u16 = 0x0140;
pub const AL_EVENT_MASK: u16 = 0x0204;
pub const AL_EVENT_REQ: u16 = 0x0220;
pub const WD_STATUS: u16 = 0x0440;
pub const SM_BASE: u16 = 0x0800;
pub const DC_SYS_TIME: u16 = 0x0910;

// 标准地址空间边界
pub const PRAM_START: u16 = 0x1000;
pub const PRAM_END: usize = 0x2000; // 4 KB DPRAM: 0x1000..=0x1FFF
pub const SM_COUNT: u8 = 4;

// AL_CONTROL / AL_STATUS 位掩码
pub const AL_STATE_MASK: u16 = 0x000F;
pub const AL_ERR_OR_ACK: u16 = 0x0010;

// AL Event 位定义 (AL_EVENT_MASK / AL_EVENT_REQ)
pub const AL_EVENT_AL_CONTROL: u32 = 1 << 0;
pub const AL_EVENT_DC_LATCH: u32 = 1 << 1;
pub const AL_EVENT_DC_SYNC0: u32 = 1 << 2;
pub const AL_EVENT_DC_SYNC1: u32 = 1 << 3;
pub const AL_EVENT_SM_CHANGE: u32 = 1 << 4;
pub const AL_EVENT_EEPROM: u32 = 1 << 5;
pub const AL_EVENT_WATCHDOG: u32 = 1 << 6;

/// 获取指定 SyncManager (`0..=3`) 对应的 AL Event 掩码位
pub const fn al_event_sm(sm: u8) -> u32 {
    1 << (8 + sm)
}

/// EtherCAT 应用层状态机 (ESM) 状态
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
#[repr(u8)]
pub enum AlState {
    Init = 0x01,
    PreOp = 0x02,
    Boot = 0x03,
    SafeOp = 0x04,
    Op = 0x08,
}

impl AlState {
    pub const fn from_raw(raw: u8) -> Option<Self> {
        match raw & 0x0F {
            0x01 => Some(Self::Init),
            0x02 => Some(Self::PreOp),
            0x03 => Some(Self::Boot),
            0x04 => Some(Self::SafeOp),
            0x08 => Some(Self::Op),
            _ => None,
        }
    }
}

/// 主站请求的 `AL_CONTROL` (`0x0120`) 解析结果
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct AlControl {
    /// 低 4 位原始目标状态值
    pub raw_state: u8,
    /// Bit 4: 错误确认标志 (Error Ind Ack)
    pub err_ack: bool,
}

impl AlControl {
    pub const fn from_reg(reg: u16) -> Self {
        Self {
            raw_state: (reg & AL_STATE_MASK) as u8,
            err_ack: (reg & AL_ERR_OR_ACK) != 0,
        }
    }

    pub const fn state(self) -> Option<AlState> {
        AlState::from_raw(self.raw_state)
    }
}

/// SyncManager 配置与状态快照 (`0x0800 + index * 8`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct SyncManager {
    pub start_addr: u16,
    pub len: u16,
    pub control: u8,
    pub status: u8,
    pub activate: u8,
    pub pdi_ctrl: u8,
}

impl SyncManager {
    /// SyncManager 通道是否已由主站激活 (`Activate.Bit0`)
    pub const fn is_enabled(&self) -> bool {
        (self.activate & 0x01) != 0
    }

    /// 邮箱模式下缓冲区是否已满 (`Status.Bit3`)
    pub const fn mailbox_full(&self) -> bool {
        (self.status & (1 << 3)) != 0
    }
}
