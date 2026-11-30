//! Microchip LAN9252 芯片级物理驱动 (基于 OCTOSPI1 4 线 SQI)
//!
//! 芯片专有职责集中在 `driver::lan9252` 下：
//! - `regs`: LAN9252 系统级 CSR 地址、位掩码与错误定义
//! - `bus`: 4 线 SQI 传输、间接窗口与 PRAM FIFO 搬运（实现 `crate::ethercat::EscBus`）
//! - `mod`: 硬件复位、SQI 唤醒自检、25 MHz 计时器与 `CAT_IRQ` 引脚控制
//!
//! 标准 ETG.1000 ESC 寄存器、状态机与 SyncManager 操作位于 `crate::ethercat`。

#![allow(dead_code)]

mod bus;
pub mod regs;

use defmt::{info, warn};
use embassy_stm32::{gpio::Output, mode::Blocking, ospi::Ospi, peripherals::OCTOSPI1};
use embassy_time::Timer;

pub use regs::{Error, Lan9252Info, csr};

use crate::ethercat::{EscBus, regs as esc_regs};
use regs::BYTE_TEST_MAGIC;

/// LAN9252 4 线 SQI 物理驱动
pub struct Lan9252<'d> {
    pub(super) ospi: Ospi<'d, OCTOSPI1, Blocking>,
    nrst: Output<'d>,
}

impl<'d> Lan9252<'d> {
    pub fn new(ospi: Ospi<'d, OCTOSPI1, Blocking>, nrst: Output<'d>) -> Self {
        Self { ospi, nrst }
    }

    // =========================================================================
    // 芯片复位、SQI 初始化与硬件自检
    // =========================================================================

    /// 硬件复位 LAN9252 (`CAT_NRST` 低 10ms -> 高 20ms)
    pub async fn hard_reset(&mut self) {
        self.nrst.set_low();
        Timer::after_millis(10).await;
        self.nrst.set_high();
        Timer::after_millis(20).await;
    }

    async fn wait_byte_test(&mut self) -> Result<(), Error> {
        let mut byte_test = 0;
        for _ in 0..50 {
            self.enter_sqi()?;
            byte_test = self.read_csr_u32(csr::BYTE_TEST)?;
            if byte_test == BYTE_TEST_MAGIC {
                return Ok(());
            }
            Timer::after_millis(10).await;
        }
        let id_rev = self.read_csr_u32(csr::ID_REV)?;
        let hw_cfg = self.read_csr_u32(csr::HW_CFG)?;
        warn!(
            "LAN9252 SQI check failed: byte_test={:#010x} id_rev={:#010x} hw_cfg={:#010x}",
            byte_test, id_rev, hw_cfg
        );
        Err(Error::ByteTestFailed(byte_test))
    }

    async fn wait_hw_ready(&mut self) -> Result<u32, Error> {
        let mut hw_cfg = 0;
        for _ in 0..50 {
            hw_cfg = self.read_csr_u32(csr::HW_CFG)?;
            if (hw_cfg & csr::HW_CFG_READY) != 0 {
                return Ok(hw_cfg);
            }
            Timer::after_millis(10).await;
        }
        Err(Error::NotReadyTimeout(hw_cfg))
    }

    /// 硬件复位芯片、切入 4 线 SQI、等待设备就绪并关闭默认中断
    pub async fn init(&mut self) -> Result<(u16, u16, u32), Error> {
        self.hard_reset().await;
        self.wait_byte_test().await?;
        let hw_cfg = self.wait_hw_ready().await?;

        let id_rev = self.read_csr_u32(csr::ID_REV)?;
        let chip_id = (id_rev >> 16) as u16;
        let chip_rev = (id_rev & 0xFFFF) as u16;
        if chip_id != 0x9252 {
            return Err(Error::UnexpectedChipId(id_rev));
        }

        self.write_csr_u32(csr::INT_EN, 0)?;
        self.write_csr_u32(csr::INT_STS, 0xFFFF_FFFF)?;
        self.write_al_event_mask(0)?;

        Ok((chip_id, chip_rev, hw_cfg))
    }

    /// 软复位内部 EtherCAT Core（保持当前 4 线 SQI 主机接口状态不变）
    pub async fn reset_ecat_core(&mut self) -> Result<(), Error> {
        self.write_csr_u32(csr::RESET_CTL, csr::RESET_ETHERCAT)?;
        for _ in 0..50 {
            if (self.read_csr_u32(csr::RESET_CTL)? & csr::RESET_ETHERCAT) == 0 {
                return Ok(());
            }
            Timer::after_millis(2).await;
        }
        Err(Error::BusyTimeout)
    }

    /// 执行完整硬件初始化与芯片/ESC/时钟自检
    pub async fn probe(&mut self) -> Result<Lan9252Info, Error> {
        let (chip_id, chip_rev, hw_cfg) = self.init().await?;

        let t0 = self.read_free_run()?;
        Timer::after_millis(10).await;
        let t1 = self.read_free_run()?;
        let free_run_delta_10ms = t1.wrapping_sub(t0);
        if free_run_delta_10ms == 0 {
            return Err(Error::FreeRunNotTicking);
        }

        let esc_id: u32 = self.read_esc_reg(esc_regs::TYPE)?;
        let info_res = Lan9252Info {
            chip_id,
            chip_rev,
            hw_cfg,
            esc_type: (esc_id & 0xFF) as u8,
            esc_rev: ((esc_id >> 8) & 0xFF) as u8,
            esc_build: (esc_id >> 16) as u16,
            free_run_delta_10ms,
        };
        info!(
            "LAN9252 SQI OK: chip={:#06x} rev={:#06x} esc={:#04x}/{:#06x} hw_cfg={:#010x} free_run_10ms={}",
            info_res.chip_id,
            info_res.chip_rev,
            info_res.esc_type,
            info_res.esc_build,
            info_res.hw_cfg,
            info_res.free_run_delta_10ms
        );
        Ok(info_res)
    }

    /// 读取 25 MHz 自由运行计数器 (`FREE_RUN`, `0x009C`)
    pub fn read_free_run(&mut self) -> Result<u32, Error> {
        self.read_csr_u32(csr::FREE_RUN)
    }

    // =========================================================================
    // 芯片级硬件中断引脚控制 (CAT_IRQ)
    // =========================================================================

    /// 配置 `IRQ` 引脚输出极性与驱动类型，并开启 `IRQ_EN`
    pub fn configure_irq(&mut self, active_high: bool, push_pull: bool) -> Result<(), Error> {
        let mut cfg = csr::IRQ_EN;
        if active_high {
            cfg |= csr::IRQ_POL_HIGH;
        }
        if push_pull {
            cfg |= csr::IRQ_TYPE_PUSHPULL;
        }
        self.write_csr_u32(csr::IRQ_CFG, cfg)
    }

    /// 开启或关闭 EtherCAT Core 顶层中断 (`INT_EN.ECAT_INT`)
    pub fn set_ecat_irq_enable(&mut self, enable: bool) -> Result<(), Error> {
        let mut en = self.read_csr_u32(csr::INT_EN)?;
        if enable {
            en |= csr::INT_ECAT;
        } else {
            en &= !csr::INT_ECAT;
        }
        self.write_csr_u32(csr::INT_EN, en)
    }

    /// 读取顶层中断状态寄存器 (`INT_STS`, `0x0058`)
    pub fn read_int_status(&mut self) -> Result<u32, Error> {
        self.read_csr_u32(csr::INT_STS)
    }

    /// 写 1 清除顶层中断状态位 (`INT_STS`, `0x0058`)
    pub fn clear_int_status(&mut self, mask: u32) -> Result<(), Error> {
        self.write_csr_u32(csr::INT_STS, mask)
    }
}
