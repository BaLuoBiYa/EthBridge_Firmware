//! LAN9252 OCTOSPI1 (SPI + 4线 SQI) 完整自检任务

use defmt::error;
use embassy_stm32::{gpio::Output, mode::Blocking, ospi::Ospi, peripherals::OCTOSPI1};

use crate::driver::lan9252::Lan9252;

pub async fn run(octospi1: Ospi<'static, OCTOSPI1, Blocking>, cat_nrst: Output<'static>) {
    let mut lan9252 = Lan9252::new(octospi1, cat_nrst);
    if let Err(e) = lan9252.probe().await {
        error!("LAN9252 probe failed: {:?}", e);
    }
}
