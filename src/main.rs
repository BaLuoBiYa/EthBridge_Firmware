#![no_std]
#![no_main]

mod board;

use defmt::*;
use embassy_executor::Spawner;
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _board = board::init();
    info!("STM32H563RGT6 board initialized!");

    loop {
        info!("heartbeat");
        Timer::after_millis(1000).await;
    }
}
