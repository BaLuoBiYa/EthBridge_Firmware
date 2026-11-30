//! 与具体芯片无关的 EtherCAT 从站控制器 (ESC) 总线抽象与通用协议操作

#![allow(dead_code)]

use super::regs::{self, AlControl, AlState, SyncManager};

mod sealed {
    pub trait Sealed {}
}

/// 支持小端定宽读写的 ESC 寄存器标量类型 (`u8` / `u16` / `u32` / `u64`)
pub trait EscReg: sealed::Sealed + Copy {
    fn read_from<B: EscBus + ?Sized>(bus: &mut B, addr: u16) -> Result<Self, B::Error>;
    fn write_to<B: EscBus + ?Sized>(self, bus: &mut B, addr: u16) -> Result<(), B::Error>;
}

macro_rules! impl_esc_reg {
    ($($t:ty),+ $(,)?) => {
        $(
            impl sealed::Sealed for $t {}
            impl EscReg for $t {
                #[inline]
                fn read_from<B: EscBus + ?Sized>(bus: &mut B, addr: u16) -> Result<Self, B::Error> {
                    let mut buf = [0u8; core::mem::size_of::<Self>()];
                    bus.read_esc(addr, &mut buf)?;
                    Ok(Self::from_le_bytes(buf))
                }

                #[inline]
                fn write_to<B: EscBus + ?Sized>(self, bus: &mut B, addr: u16) -> Result<(), B::Error> {
                    bus.write_esc(addr, &self.to_le_bytes())
                }
            }

        )+
    };
}

impl_esc_reg!(u8, u16, u32, u64);

/// EtherCAT 从站控制器底层访问抽象
///
/// 芯片驱动（如 `Lan9252`）只需实现 4 个基础读写原语，即可自动获得定宽寄存器、
/// 统一地址空间路由、ESM 状态机、AL Event 与 SyncManager 等全部标准协议操作。
pub trait EscBus {
    type Error;

    fn invalid_address() -> Self::Error;

    /// 读取 ESC Core 寄存器区 (`0x0000..0x0FFF`)
    fn read_esc(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// 写入 ESC Core 寄存器区 (`0x0000..0x0FFF`)
    fn write_esc(&mut self, addr: u16, data: &[u8]) -> Result<(), Self::Error>;

    /// 读取 Process Data RAM (`0x1000..0x1FFF`)
    fn read_pram(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// 写入 Process Data RAM (`0x1000..0x1FFF`)
    fn write_pram(&mut self, addr: u16, data: &[u8]) -> Result<(), Self::Error>;

    // =========================================================================
    // 泛型定宽寄存器与统一地址空间路由
    // =========================================================================

    /// 按标量类型 (`u8` / `u16` / `u32` / `u64`) 读取 ESC Core 寄存器
    #[inline]
    fn read_esc_reg<T: EscReg>(&mut self, addr: u16) -> Result<T, Self::Error> {
        T::read_from(self, addr)
    }

    /// 按标量类型 (`u8` / `u16` / `u32` / `u64`) 写入 ESC Core 寄存器
    #[inline]
    fn write_esc_reg<T: EscReg>(&mut self, addr: u16, val: T) -> Result<(), Self::Error> {
        val.write_to(self, addr)
    }

    /// 统一读取 ESC 地址空间 (`0x0000..0x1FFF`)，自动路由寄存器区与 PRAM 区
    fn read(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Self::Error> {
        if buf.is_empty() {
            return Ok(());
        }
        let end = (addr as usize) + buf.len();
        if end > regs::PRAM_END {
            return Err(Self::invalid_address());
        }
        if end <= regs::PRAM_START as usize {
            self.read_esc(addr, buf)
        } else if addr >= regs::PRAM_START {
            self.read_pram(addr, buf)
        } else {
            let split = (regs::PRAM_START - addr) as usize;
            self.read_esc(addr, &mut buf[..split])?;
            self.read_pram(regs::PRAM_START, &mut buf[split..])
        }
    }

    /// 统一写入 ESC 地址空间 (`0x0000..0x1FFF`)，自动路由寄存器区与 PRAM 区
    fn write(&mut self, addr: u16, data: &[u8]) -> Result<(), Self::Error> {
        if data.is_empty() {
            return Ok(());
        }
        let end = (addr as usize) + data.len();
        if end > regs::PRAM_END {
            return Err(Self::invalid_address());
        }
        if end <= regs::PRAM_START as usize {
            self.write_esc(addr, data)
        } else if addr >= regs::PRAM_START {
            self.write_pram(addr, data)
        } else {
            let split = (regs::PRAM_START - addr) as usize;
            self.write_esc(addr, &data[..split])?;
            self.write_pram(regs::PRAM_START, &data[split..])
        }
    }

    // =========================================================================
    // 标准 ESM 状态机、AL Event 与 SyncManager 常用操作
    // =========================================================================

    /// 读取数据链路状态 (`DL_STATUS`, `0x0110`)
    fn read_dl_status(&mut self) -> Result<u16, Self::Error> {
        self.read_esc_reg(regs::DL_STATUS)
    }

    /// 读取主站请求的 `AL_CONTROL` (`0x0120`)
    fn read_al_control(&mut self) -> Result<AlControl, Self::Error> {
        Ok(AlControl::from_reg(self.read_esc_reg(regs::AL_CONTROL)?))
    }

    /// 读取从站当前 `AL_STATUS` (`0x0130`) 原始值
    fn read_al_status(&mut self) -> Result<u16, Self::Error> {
        self.read_esc_reg(regs::AL_STATUS)
    }

    /// 按 ETG.1000 规范先写 `AL_STATUS_CODE` (`0x0134`)，再更新 `AL_STATUS` (`0x0130`)
    fn write_al_status(
        &mut self,
        state: AlState,
        err_ind: bool,
        status_code: u16,
    ) -> Result<(), Self::Error> {
        self.write_esc_reg(regs::AL_STATUS_CODE, status_code)?;
        let mut status = state as u16;
        if err_ind {
            status |= regs::AL_ERR_OR_ACK;
        }
        self.write_esc_reg(regs::AL_STATUS, status)
    }

    /// 读取 PDI `AL_EVENT_REQ` (`0x0220`)
    fn read_al_event_req(&mut self) -> Result<u32, Self::Error> {
        self.read_esc_reg(regs::AL_EVENT_REQ)
    }

    /// 读取 PDI `AL_EVENT_MASK` (`0x0204`)
    fn read_al_event_mask(&mut self) -> Result<u32, Self::Error> {
        self.read_esc_reg(regs::AL_EVENT_MASK)
    }

    /// 设置 PDI `AL_EVENT_MASK` (`0x0204`)
    fn write_al_event_mask(&mut self, mask: u32) -> Result<(), Self::Error> {
        self.write_esc_reg(regs::AL_EVENT_MASK, mask)
    }

    /// 读取过程数据看门狗状态 (`WD_STATUS`, `0x0440`)
    fn read_wd_status(&mut self) -> Result<u16, Self::Error> {
        self.read_esc_reg(regs::WD_STATUS)
    }

    /// 读取指定 SyncManager (`0..=3`) 的 8 字节配置与运行状态
    fn read_sm(&mut self, index: u8) -> Result<SyncManager, Self::Error> {
        if index >= regs::SM_COUNT {
            return Err(Self::invalid_address());
        }
        let mut raw = [0u8; 8];
        self.read_esc(regs::SM_BASE + (index as u16) * 8, &mut raw)?;
        Ok(SyncManager {
            start_addr: u16::from_le_bytes([raw[0], raw[1]]),
            len: u16::from_le_bytes([raw[2], raw[3]]),
            control: raw[4],
            status: raw[5],
            activate: raw[6],
            pdi_ctrl: raw[7],
        })
    }

    /// 通过 PDI 控制指定 SyncManager (`0..=3`) 的挂起/恢复 (`PDI Control.Bit0`)
    fn set_sm_pdi_deactivate(&mut self, index: u8, deactivate: bool) -> Result<(), Self::Error> {
        if index >= regs::SM_COUNT {
            return Err(Self::invalid_address());
        }
        let addr = regs::SM_BASE + (index as u16) * 8 + 7;
        let mut pdi: u8 = self.read_esc_reg(addr)?;
        if deactivate {
            pdi |= 0x01;
        } else {
            pdi &= !0x01;
        }
        self.write_esc_reg(addr, pdi)
    }
}
