//! Microchip LAN9252 EtherCAT 从站控制器驱动 (基于 OCTOSPI1 SPI/SQI)

#![allow(dead_code)]

use defmt::{info, warn};
use embassy_stm32::{
    gpio::Output,
    mode::Blocking,
    ospi::{AddressSize, DummyCycles, Ospi, OspiError, OspiWidth, TransferConfig},
    peripherals::OCTOSPI1,
};
use embassy_time::{Duration, Timer};

const CMD_SPI_READ: u32 = 0x03;
const CMD_FAST_READ: u32 = 0x0B;
const CMD_ENABLE_SQI: u32 = 0x38;
const CMD_RESET_SQI: u32 = 0xFF;

const REG_ID_REV: u32 = 0x0050;
const REG_BYTE_TEST: u32 = 0x0064;
const REG_HW_CFG: u32 = 0x0074;
const REG_FREE_RUN: u32 = 0x009C;

const BYTE_TEST_MAGIC: u32 = 0x8765_4321;
const HW_CFG_READY_BIT: u32 = 1 << 27;

#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct Lan9252Info {
    pub chip_id: u16,
    pub chip_rev: u16,
    pub hw_cfg: u32,
    pub free_run_delta_10ms: u32,
    pub sqi_ok: bool,
}

#[derive(Debug, defmt::Format)]
pub enum ProbeError {
    Ospi(OspiError),
    NotReadyTimeout(u32),
    ByteTestFailed(u32),
    UnexpectedChipId(u32),
    FreeRunNotTicking,
}

impl From<OspiError> for ProbeError {
    fn from(e: OspiError) -> Self {
        Self::Ospi(e)
    }
}

pub struct Lan9252<'d> {
    ospi: Ospi<'d, OCTOSPI1, Blocking>,
    nrst: Output<'d>,
    sqi_enabled: bool,
}

impl<'d> Lan9252<'d> {
    pub fn new(ospi: Ospi<'d, OCTOSPI1, Blocking>, nrst: Output<'d>) -> Self {
        Self {
            ospi,
            nrst,
            sqi_enabled: false,
        }
    }

    /// 硬件复位 LAN9252 (`CAT_NRST` 低 10ms -> 高 20ms)
    pub async fn hard_reset(&mut self) {
        self.sqi_enabled = false;
        self.nrst.set_low();
        Timer::after_millis(10).await;
        self.nrst.set_high();
        Timer::after_millis(20).await;
    }

    /// 发送 Reset SQI (`0xFF`) 指令，确保接口回到单线 SPI 模式
    pub fn reset_sqi(&mut self) -> Result<(), OspiError> {
        let width = if self.sqi_enabled {
            OspiWidth::QUAD
        } else {
            OspiWidth::SING
        };
        self.ospi.blocking_command(&TransferConfig {
            iwidth: width,
            instruction: Some(CMD_RESET_SQI),
            isize: AddressSize::_8Bit,
            ..Default::default()
        })?;
        self.sqi_enabled = false;
        Ok(())
    }

    /// 发送 Enable SQI (`0x38`) 指令，切换到 4 线 SQI 模式
    pub fn enable_sqi(&mut self) -> Result<(), OspiError> {
        if !self.sqi_enabled {
            self.ospi.blocking_command(&TransferConfig {
                iwidth: OspiWidth::SING,
                instruction: Some(CMD_ENABLE_SQI),
                isize: AddressSize::_8Bit,
                ..Default::default()
            })?;
            self.sqi_enabled = true;
        }
        Ok(())
    }

    /// 读取 32-bit CSR 寄存器（自动适配当前 SPI / SQI 模式）
    pub fn read_csr_u32(&mut self, addr: u16) -> Result<u32, OspiError> {
        let mut buf = [0u8; 4];
        let cfg = if self.sqi_enabled {
            TransferConfig {
                iwidth: OspiWidth::QUAD,
                instruction: Some(CMD_FAST_READ),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::QUAD,
                address: Some(addr as u32),
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::QUAD,
                dummy: DummyCycles::_6, // LAN9252 SQI Fast Read: 3 dummy bytes = 6 SQI clocks
                ..Default::default()
            }
        } else {
            TransferConfig {
                iwidth: OspiWidth::SING,
                instruction: Some(CMD_SPI_READ),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::SING,
                address: Some(addr as u32),
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::SING,
                dummy: DummyCycles::_0,
                ..Default::default()
            }
        };

        self.ospi.blocking_read(&mut buf, cfg)?;
        Ok(u32::from_le_bytes(buf))
    }

    /// 探测 LAN9252 存在性、内部时钟运行及 SQI 4线通信是否正常
    pub async fn probe(&mut self) -> Result<Lan9252Info, ProbeError> {
        self.hard_reset().await;
        self.reset_sqi()?;

        // 1. 轮询等待 BYTE_TEST (0x0064) == 0x87654321（芯片复位加载 EEPROM 后才响应）
        let mut byte_test = 0;
        for _ in 0..50 {
            byte_test = self.read_csr_u32(REG_BYTE_TEST as u16)?;
            if byte_test == BYTE_TEST_MAGIC {
                break;
            }
            Timer::after_millis(10).await;
        }
        if byte_test != BYTE_TEST_MAGIC {
            let id_rev = self.read_csr_u32(REG_ID_REV as u16)?;
            let hw_cfg = self.read_csr_u32(REG_HW_CFG as u16)?;
            warn!(
                "LAN9252 SPI check failed: byte_test={:#010x} id_rev={:#010x} hw_cfg={:#010x}",
                byte_test, id_rev, hw_cfg
            );
            return Err(ProbeError::ByteTestFailed(byte_test));
        }

        // 2. 等待 HW_CFG.READY (bit 27) 置位（最多 500ms）
        let mut hw_cfg = 0;
        let mut ready = false;
        for _ in 0..50 {
            hw_cfg = self.read_csr_u32(REG_HW_CFG as u16)?;
            if (hw_cfg & HW_CFG_READY_BIT) != 0 {
                ready = true;
                break;
            }
            Timer::after_millis(10).await;
        }
        if !ready {
            return Err(ProbeError::NotReadyTimeout(hw_cfg));
        }

        // 3. 校验 ID_REV (0x0050)
        let id_rev = self.read_csr_u32(REG_ID_REV as u16)?;
        let chip_id = (id_rev >> 16) as u16;
        let chip_rev = (id_rev & 0xFFFF) as u16;
        if chip_id != 0x9252 {
            return Err(ProbeError::UnexpectedChipId(id_rev));
        }

        // 4. 检测 FREE_RUN (0x005C) 25MHz 自由运行计数器是否在走时
        let t0 = self.read_csr_u32(REG_FREE_RUN as u16)?;
        Timer::after(Duration::from_millis(10)).await;
        let t1 = self.read_csr_u32(REG_FREE_RUN as u16)?;
        let free_run_delta_10ms = t1.wrapping_sub(t0);
        if free_run_delta_10ms == 0 {
            return Err(ProbeError::FreeRunNotTicking);
        }

        // 5. 切换到 4 线 SQI 模式并校验 BYTE_TEST / ID_REV
        self.enable_sqi()?;
        let sqi_byte_test = self.read_csr_u32(REG_BYTE_TEST as u16)?;
        let sqi_id_rev = self.read_csr_u32(REG_ID_REV as u16)?;
        let sqi_ok = sqi_byte_test == BYTE_TEST_MAGIC && sqi_id_rev == id_rev;
        if !sqi_ok {
            warn!(
                "LAN9252 SQI verify mismatch: byte_test={:#010x}, id_rev={:#010x}",
                sqi_byte_test, sqi_id_rev
            );
        }
        // 探测完毕恢复单线 SPI，保持干净的初始状态
        let _ = self.reset_sqi();

        let info_res = Lan9252Info {
            chip_id,
            chip_rev,
            hw_cfg,
            free_run_delta_10ms,
            sqi_ok,
        };
        info!(
            "LAN9252 OK: chip={:#06x} rev={:#06x} hw_cfg={:#010x} free_run_10ms={} sqi={}",
            info_res.chip_id,
            info_res.chip_rev,
            info_res.hw_cfg,
            info_res.free_run_delta_10ms,
            info_res.sqi_ok
        );
        Ok(info_res)
    }
}
