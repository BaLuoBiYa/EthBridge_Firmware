//! LAN9252 4 线 SQI 物理传输层：系统 CSR、ESC 间接窗口与 PRAM FIFO 搬运

#![allow(dead_code)]

use embassy_stm32::ospi::{AddressSize, DummyCycles, OspiError, OspiWidth, TransferConfig};

use super::{
    Lan9252,
    regs::{
        CMD_ENABLE_SQI, CMD_FAST_READ, CMD_RESET_SQI, CMD_SERIAL_WRITE, Error, POLL_SPIN_LIMIT, csr,
    },
};
use crate::ethercat::{EscBus, regs as esc_regs};

impl<'d> Lan9252<'d> {
    /// 唤醒片选并从上电默认单线模式切入 4 线 SQI 模式
    pub(super) fn enter_sqi(&mut self) -> Result<(), OspiError> {
        self.ospi.blocking_command(&TransferConfig {
            iwidth: OspiWidth::QUAD,
            instruction: Some(CMD_RESET_SQI),
            isize: AddressSize::_8Bit,
            ..Default::default()
        })?;
        self.ospi.blocking_command(&TransferConfig {
            iwidth: OspiWidth::SING,
            instruction: Some(CMD_ENABLE_SQI),
            isize: AddressSize::_8Bit,
            ..Default::default()
        })
    }

    /// 通过 4 线 SQI 读取 32-bit 系统 CSR 寄存器
    pub fn read_csr_u32(&mut self, addr: u16) -> Result<u32, Error> {
        let mut buf = [0u8; 4];
        self.ospi.blocking_read(
            &mut buf,
            TransferConfig {
                iwidth: OspiWidth::QUAD,
                instruction: Some(CMD_FAST_READ),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::QUAD,
                address: Some(addr as u32),
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::QUAD,
                dummy: DummyCycles::_6, // 3 dummy bytes = 6 SQI clocks
                ..Default::default()
            },
        )?;
        Ok(u32::from_le_bytes(buf))
    }

    /// 通过 4 线 SQI 写入 32-bit 系统 CSR 寄存器
    pub fn write_csr_u32(&mut self, addr: u16, val: u32) -> Result<(), Error> {
        let buf = val.to_le_bytes();
        self.ospi.blocking_write(
            &buf,
            TransferConfig {
                iwidth: OspiWidth::QUAD,
                instruction: Some(CMD_SERIAL_WRITE),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::QUAD,
                address: Some(addr as u32),
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::QUAD,
                dummy: DummyCycles::_0,
                ..Default::default()
            },
        )?;
        Ok(())
    }

    // =========================================================================
    // ESC Core 间接窗口底层原语 (0x0000..0x0FFF)
    // =========================================================================

    fn wait_esc_csr_idle(&mut self) -> Result<(), Error> {
        for _ in 0..POLL_SPIN_LIMIT {
            if (self.read_csr_u32(csr::ECAT_CSR_CMD)? & csr::CSR_BUSY) == 0 {
                return Ok(());
            }
        }
        Err(Error::BusyTimeout)
    }

    fn esc_csr_read_raw(&mut self, addr: u16, size: u8) -> Result<u32, Error> {
        self.wait_esc_csr_idle()?;
        let cmd = csr::CSR_BUSY | csr::CSR_READ | ((size as u32) << 16) | (addr as u32);
        self.write_csr_u32(csr::ECAT_CSR_CMD, cmd)?;
        self.wait_esc_csr_idle()?;
        self.read_csr_u32(csr::ECAT_CSR_DATA)
    }

    fn esc_csr_write_raw(&mut self, addr: u16, size: u8, val: u32) -> Result<(), Error> {
        self.wait_esc_csr_idle()?;
        self.write_csr_u32(csr::ECAT_CSR_DATA, val)?;
        let cmd = csr::CSR_BUSY | ((size as u32) << 16) | (addr as u32);
        self.write_csr_u32(csr::ECAT_CSR_CMD, cmd)?;
        self.wait_esc_csr_idle()
    }

    // =========================================================================
    // PRAM 硬件 FIFO 底层原语 (0x1000..0x1FFF)
    // =========================================================================

    fn wait_pram_idle(&mut self, cmd_reg: u16) -> Result<(), Error> {
        for _ in 0..POLL_SPIN_LIMIT {
            if (self.read_csr_u32(cmd_reg)? & csr::PRAM_BUSY) == 0 {
                return Ok(());
            }
        }
        Err(Error::BusyTimeout)
    }

    fn wait_pram_fifo_count(&mut self, cmd_reg: u16) -> Result<usize, Error> {
        for _ in 0..POLL_SPIN_LIMIT {
            let cmd = self.read_csr_u32(cmd_reg)?;
            if (cmd & csr::PRAM_AVAIL) != 0 {
                let cnt = ((cmd >> 8) & 0x1F) as usize;
                if cnt > 0 {
                    return Ok(cnt);
                }
            }
        }
        Err(Error::BusyTimeout)
    }

    /// 校验范围、中止残留事务并启动一次 PRAM 读写，返回 `(首字对齐偏移, 总 DWORD 数)`
    fn start_pram_xfer(
        &mut self,
        addr: u16,
        len: usize,
        addr_len_reg: u16,
        cmd_reg: u16,
    ) -> Result<(usize, usize), Error> {
        if addr < esc_regs::PRAM_START || (addr as usize) + len > esc_regs::PRAM_END {
            return Err(Error::InvalidAddress);
        }
        self.write_csr_u32(cmd_reg, csr::PRAM_ABORT)?;
        self.wait_pram_idle(cmd_reg)?;

        let addr_len = ((len as u32) << 16) | (addr as u32);
        self.write_csr_u32(addr_len_reg, addr_len)?;
        self.write_csr_u32(cmd_reg, csr::PRAM_BUSY)?;

        let head_offset = (addr & 0x03) as usize;
        let total_dwords = (head_offset + len + 3) / 4;
        Ok((head_offset, total_dwords))
    }

    fn read_fifo(&mut self, buf: &mut [u8]) -> Result<(), OspiError> {
        self.ospi.blocking_read(
            buf,
            TransferConfig {
                iwidth: OspiWidth::QUAD,
                instruction: Some(CMD_FAST_READ),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::QUAD,
                address: Some(csr::PRAM_RD_FIFO as u32), // [15:14] = 00b 固定地址模式
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::QUAD,
                dummy: DummyCycles::_6,
                ..Default::default()
            },
        )
    }

    fn write_fifo(&mut self, data: &[u8]) -> Result<(), OspiError> {
        self.ospi.blocking_write(
            data,
            TransferConfig {
                iwidth: OspiWidth::QUAD,
                instruction: Some(CMD_SERIAL_WRITE),
                isize: AddressSize::_8Bit,
                adwidth: OspiWidth::QUAD,
                address: Some(csr::PRAM_WR_FIFO as u32), // [15:14] = 00b 固定地址模式
                adsize: AddressSize::_16Bit,
                dwidth: OspiWidth::QUAD,
                dummy: DummyCycles::_0,
                ..Default::default()
            },
        )
    }
}

impl EscBus for Lan9252<'_> {
    type Error = Error;

    #[inline]
    fn invalid_address() -> Self::Error {
        Error::InvalidAddress
    }

    fn read_esc(&mut self, mut addr: u16, mut buf: &mut [u8]) -> Result<(), Error> {
        if (addr as usize) + buf.len() > esc_regs::PRAM_START as usize {
            return Err(Error::InvalidAddress);
        }
        while !buf.is_empty() {
            if (addr & 0x03) == 0 && buf.len() >= 4 {
                let v = self.esc_csr_read_raw(addr, 4)?;
                buf[..4].copy_from_slice(&v.to_le_bytes());
                addr += 4;
                buf = &mut buf[4..];
            } else if (addr & 0x01) == 0 && buf.len() >= 2 {
                let v = self.esc_csr_read_raw(addr, 2)? as u16;
                buf[..2].copy_from_slice(&v.to_le_bytes());
                addr += 2;
                buf = &mut buf[2..];
            } else {
                buf[0] = self.esc_csr_read_raw(addr, 1)? as u8;
                addr += 1;
                buf = &mut buf[1..];
            }
        }
        Ok(())
    }

    fn write_esc(&mut self, mut addr: u16, mut data: &[u8]) -> Result<(), Error> {
        if (addr as usize) + data.len() > esc_regs::PRAM_START as usize {
            return Err(Error::InvalidAddress);
        }
        while !data.is_empty() {
            if (addr & 0x03) == 0 && data.len() >= 4 {
                let v = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
                self.esc_csr_write_raw(addr, 4, v)?;
                addr += 4;
                data = &data[4..];
            } else if (addr & 0x01) == 0 && data.len() >= 2 {
                let v = u16::from_le_bytes([data[0], data[1]]) as u32;
                self.esc_csr_write_raw(addr, 2, v)?;
                addr += 2;
                data = &data[2..];
            } else {
                self.esc_csr_write_raw(addr, 1, data[0] as u32)?;
                addr += 1;
                data = &data[1..];
            }
        }
        Ok(())
    }

    fn read_pram(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Ok(());
        }
        let (mut skip, mut remaining_dwords) = self.start_pram_xfer(
            addr,
            buf.len(),
            csr::ECAT_PRAM_RD_ADDR_LEN,
            csr::ECAT_PRAM_RD_CMD,
        )?;

        let mut out_offset = 0;
        let mut fifo_buf = [0u8; 64];
        while remaining_dwords > 0 {
            let dwords = self
                .wait_pram_fifo_count(csr::ECAT_PRAM_RD_CMD)?
                .min(remaining_dwords)
                .min(16);
            let raw_len = dwords * 4;

            self.read_fifo(&mut fifo_buf[..raw_len])?;

            let valid = &fifo_buf[skip..raw_len];
            skip = 0;
            let copy_len = valid.len().min(buf.len() - out_offset);
            buf[out_offset..out_offset + copy_len].copy_from_slice(&valid[..copy_len]);

            out_offset += copy_len;
            remaining_dwords -= dwords;
        }
        Ok(())
    }

    fn write_pram(&mut self, addr: u16, data: &[u8]) -> Result<(), Error> {
        if data.is_empty() {
            return Ok(());
        }
        let (mut pad_head, mut remaining_dwords) = self.start_pram_xfer(
            addr,
            data.len(),
            csr::ECAT_PRAM_WR_ADDR_LEN,
            csr::ECAT_PRAM_WR_CMD,
        )?;

        let mut in_offset = 0;
        let mut fifo_buf = [0u8; 64];
        while remaining_dwords > 0 {
            let dwords = self
                .wait_pram_fifo_count(csr::ECAT_PRAM_WR_CMD)?
                .min(remaining_dwords)
                .min(16);
            let raw_len = dwords * 4;

            fifo_buf[..raw_len].fill(0);
            let copy_len = (raw_len - pad_head).min(data.len() - in_offset);
            fifo_buf[pad_head..pad_head + copy_len]
                .copy_from_slice(&data[in_offset..in_offset + copy_len]);
            pad_head = 0;

            self.write_fifo(&fifo_buf[..raw_len])?;

            in_offset += copy_len;
            remaining_dwords -= dwords;
        }
        self.wait_pram_idle(csr::ECAT_PRAM_WR_CMD)
    }
}
