//! STM32H563RGT6 最小 A/B 分区可回退 Bootloader（硬件 `SWAP_BANK` 单固件架构）

#![no_std]
#![no_main]

mod hw;

use boot_meta::layout::{APP_VECTOR_ADDR, DEFAULT_TRIAL_WDG_MS};
use boot_meta::meta::{BootAction, decide_boot};
use cortex_m_rt::entry;

#[cfg(feature = "defmt")]
use {defmt_rtt as _, panic_probe as _};

#[cfg(not(feature = "defmt"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

macro_rules! boot_log {
    ($($arg:tt)*) => {
        #[cfg(feature = "defmt")]
        defmt::info!($($arg)*);
    };
}

#[entry]
fn main() -> ! {
    let mut flash = hw::H5Flash;
    boot_log!("Bootloader start: swap={}", hw::banks_swapped());

    match decide_boot(&mut flash) {
        BootAction::JumpActive { is_trial, image } => {
            boot_log!("Jump App: trial={}", is_trial);
            if is_trial {
                hw::start_trial_watchdog(DEFAULT_TRIAL_WDG_MS);
            }
            unsafe {
                hw::jump_to_app(APP_VECTOR_ADDR, image.initial_msp, image.reset_handler);
            }
        }
        BootAction::SwapBankAndReset { target_bank } => {
            boot_log!("Sync & swap -> bank {}", target_bank as u8);
            if flash.ensure_bootloader_mirrored().is_ok() {
                flash.swap_bank_and_reset(target_bank);
            }
            boot_log!("Mirror sync failed");
        }
        BootAction::WaitProgram => {
            boot_log!("No valid image");
        }
    }

    loop {
        cortex_m::asm::wfi();
    }
}
