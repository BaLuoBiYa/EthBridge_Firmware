#![no_std]
#![no_main]

mod board;
mod driver;
mod ethercat;
mod net;
mod task;
mod test;

use defmt::*;
use embassy_executor::Spawner;
use embassy_stm32::timer::Channel;
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

use crate::driver::ws2812::{self, Ws2812};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let board = board::init();
    info!("STM32H563RGT6 board initialized!");

    // 启动 WS2812 状态灯任务（按链路、节点运行态与 OTA 状态自动切换灯效）
    let led = Ws2812::<_, _, _, { ws2812::buf_len(1) }>::new(
        board.ws2812_pwm,
        Channel::Ch1,
        board.ws2812_dma,
        board::Irqs,
    );
    spawner.spawn(task::led::led_task(led).unwrap());
    task::led::set_brightness(10);

    // 启动二层以太网透传收发、控制面路由与 OTA 升级任务
    spawner.spawn(task::net::net_task(board.eth).unwrap());
    spawner.spawn(task::net::net_status_task().unwrap());
    spawner.spawn(task::ctrl::ctrl_task().unwrap());
    spawner.spawn(task::update::update_task().unwrap());

    // 启动 RS-485 与 CAN/FDCAN 外设配置与透传任务（未启用对应硬件自检 feature 时默认启用）
    #[cfg(not(feature = "rs485-test"))]
    task::rs485::spawn_all(spawner, board.usart1, board.usart6, board.uart4, board.uart5);
    #[cfg(not(feature = "can-test"))]
    task::can::spawn_all(spawner, board.fdcan1, board.fdcan2);

    // 关闭 PC 电源
    let mut en_pc = board.en_pc;
    en_pc.set_low();

    // 按需启动板级硬件自检/压测任务 (由 Cargo features 控制)
    #[cfg(feature = "net-bench")]
    test::net_bench::spawn(spawner);
    #[cfg(feature = "lan9252-test")]
    spawner.spawn(test::lan9252::task(board.octospi1, board.cat_nrst).unwrap());
    #[cfg(feature = "rs485-test")]
    spawner.spawn(
        test::rs485::task(board.usart1, board.usart6, board.uart4, board.uart5).unwrap(),
    );
    #[cfg(feature = "can-test")]
    spawner.spawn(test::can::task(board.fdcan1, board.fdcan2).unwrap());

    loop {
        info!("heartbeat");
        Timer::after_millis(1000).await;
    }
}
