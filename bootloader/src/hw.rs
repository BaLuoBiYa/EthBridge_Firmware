//! STM32H563RGT6 Bootloader 寄存器级硬件抽象
//!
//! 仅操作 2 个外设：`FLASH`（含 ECC NMI 容错与 `SWAP_BANK`）、`IWDG` 及 Cortex-M33 内核寄存器。

use core::arch::asm;
use core::ptr::read_volatile;

pub use boot_meta::h5_flash::banks_swapped;
use boot_meta::h5_flash;
use boot_meta::layout::{
    BOOTLOADER_SECTORS, BOOTLOADER_SIZE, FLASH_BASE, FLASH_WRITE_SIZE, INACTIVE_BANK_BASE,
    META_SECTOR_INDEX, PhysBank,
};
use boot_meta::meta::{BootFlash, FlashError};
use cortex_m::peripheral::{NVIC, SCB, SYST};
use stm32_metapac as pac;
use stm32_metapac::flash::vals::OptsrSwapBank;
use stm32_metapac::iwdg::vals::{Key, Pr};

/// 启动硬件独立看门狗 `IWDG`（基于 32 kHz LSI，/256 分频 -> 8 ms/tick）
pub fn start_trial_watchdog(timeout_ms: u32) {
    let reload = (timeout_ms.div_ceil(8).clamp(1, 0x0FFF) as u16).saturating_sub(1);
    let wdg = pac::IWDG;
    wdg.kr().write(|w| w.set_key(Key::START));
    wdg.kr().write(|w| w.set_key(Key::ENABLE));
    wdg.pr().write(|w| w.set_pr(Pr::DIVIDE_BY256));
    wdg.rlr().write(|w| w.set_rl(reload));
    while wdg.sr().read().pvu() || wdg.sr().read().rvu() {}
    wdg.kr().write(|w| w.set_key(Key::RESET));
}

pub struct H5Flash;

impl H5Flash {
    fn bootloader_equal() -> bool {
        h5_flash::with_ecc_guard(|| {
            let words = (BOOTLOADER_SIZE as usize) / 4;
            for i in 0..words {
                let a = unsafe { read_volatile((FLASH_BASE as *const u32).add(i)) };
                let b = unsafe { read_volatile((INACTIVE_BANK_BASE as *const u32).add(i)) };
                if a != b {
                    return false;
                }
            }
            true
        })
        .unwrap_or(false)
    }

    /// 翻转 `SWAP_BANK` 前确保对侧物理 Bank 头部 (`0x0808_0000..+16K`) 已同步相同的 Bootloader 镜像
    pub fn ensure_bootloader_mirrored(&self) -> Result<(), FlashError> {
        if Self::bootloader_equal() {
            return Ok(());
        }

        let inactive_phys = PhysBank::inactive(self.swapped());
        for sec in 0..BOOTLOADER_SECTORS {
            h5_flash::erase_physical_sector(inactive_phys, sec)?;
        }

        let mut off = 0u32;
        while off < BOOTLOADER_SIZE {
            let mut qw = [0xFFu8; FLASH_WRITE_SIZE];
            for (i, dst) in qw.iter_mut().enumerate() {
                *dst = unsafe { read_volatile((FLASH_BASE + off + i as u32) as *const u8) };
            }
            if !qw.iter().all(|&b| b == 0xFF) {
                h5_flash::program_quadword(INACTIVE_BANK_BASE + off, &qw)?;
            }
            off += FLASH_WRITE_SIZE as u32;
        }

        if Self::bootloader_equal() {
            Ok(())
        } else {
            Err(FlashError::Program)
        }
    }

    /// 以 `OPTSR_CUR` 为基准仅翻转 `SWAP_BANK` 位，提交选项字节并软复位
    pub fn swap_bank_and_reset(&self, target_bank: PhysBank) -> ! {
        let _ = h5_flash::wait_ready();
        h5_flash::clear_flags();

        if pac::FLASH.optcr().read().optlock() {
            pac::FLASH.optkeyr().write_value(0x0819_2A3B);
            pac::FLASH.optkeyr().write_value(0x4C5D_6E7F);
            while pac::FLASH.optcr().read().optlock() {}
        }

        let target_swap = if target_bank.requires_swap() {
            OptsrSwapBank::B_0X1
        } else {
            OptsrSwapBank::B_0X0
        };
        let mut prg = pac::FLASH.optsr_cur().read();
        prg.set_swap_bank(target_swap);
        pac::FLASH.optsr_prg().write_value(prg);

        pac::FLASH.optcr().modify(|w| w.set_optstrt(true));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        while pac::FLASH.optcr().read().optstrt() || pac::FLASH.nssr().read().bsy() {}

        pac::FLASH.optcr().modify(|w| w.set_optlock(true));
        SCB::sys_reset()
    }
}

impl BootFlash for H5Flash {
    #[inline]
    fn swapped(&self) -> bool {
        banks_swapped()
    }

    fn read_checked(&self, cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError> {
        h5_flash::read_checked(cpu_addr, buf)
    }

    fn write_quadword(
        &mut self,
        cpu_addr: u32,
        data: &[u8; FLASH_WRITE_SIZE],
    ) -> Result<(), FlashError> {
        h5_flash::program_quadword(cpu_addr, data)
    }

    fn erase_meta_sector(&mut self, bank: PhysBank) -> Result<(), FlashError> {
        h5_flash::erase_physical_sector(bank, META_SECTOR_INDEX)
    }
}

/// 清理 Bootloader 硬件状态并干净跳转至统一运行地址 (`0x0800_6400`) 的 App
pub unsafe fn jump_to_app(vtor: u32, msp: u32, reset_handler: u32) -> ! {
    cortex_m::interrupt::disable();

    unsafe {
        let syst = &*SYST::PTR;
        syst.csr.write(0);
        syst.rvr.write(0);
        syst.cvr.write(0);

        let nvic = &*NVIC::PTR;
        for i in 0..5 {
            nvic.icer[i].write(0xFFFF_FFFF);
            nvic.icpr[i].write(0xFFFF_FFFF);
        }
    }

    // 清零 Cortex-M33 栈下限寄存器 MSPLIM，避免切换 MSP 时误触发 STKOF
    unsafe {
        asm!("msr msplim, {z}", z = in(reg) 0u32, options(nomem, nostack));
        (*SCB::PTR).vtor.write(vtor);
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();

    unsafe {
        asm!(
            "msr msp, {msp}",
            "dsb",
            "isb",
            "cpsie i",
            "bx {entry}",
            msp = in(reg) msp,
            entry = in(reg) reset_handler,
            options(noreturn)
        );
    }
}
