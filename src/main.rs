#![no_std]
#![no_main]

mod board;
mod driver;
mod ethercat;
mod task;
mod test;

use cortex_m::singleton;
use defmt::*;
use embassy_executor::Spawner;
use embassy_net::{Config as NetConfig, Ipv4Address, Ipv4Cidr, StackResources, StaticConfigV4};
use embassy_stm32::timer::Channel;
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

use crate::driver::ws2812::{self, Rgb, Ws2812};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let board = board::init();
    info!("STM32H563RGT6 board initialized!");

    // 启动 WS2812 状态灯任务，并设置初始颜色
    let led = Ws2812::<_, _, _, { ws2812::buf_len(1) }>::new(
        board.ws2812_pwm,
        Channel::Ch1,
        board.ws2812_dma,
        board::Irqs,
    );
    spawner.spawn(task::led::led_task(led).unwrap());
    task::led::set_brightness(10);
    task::led::set_color(Rgb::BLUE);

    // 初始化以太网协议栈 (静态 IPv4)
    let net_config = NetConfig::ipv4_static(StaticConfigV4 {
        address: Ipv4Cidr::new(Ipv4Address::new(192, 168, 1, 12), 24),
        gateway: Some(Ipv4Address::new(192, 168, 1, 1)),
        dns_servers: Default::default(),
    });
    let resources =
        singleton!(: StackResources<{ test::STACK_RESOURCES }> = StackResources::new()).unwrap();
    let seed = 0x1234_5678_9abc_def0;
    let (stack, runner) = embassy_net::new(board.eth, net_config, resources, seed);

    spawner.spawn(task::net::net_task(runner).unwrap());
    spawner.spawn(task::net::net_status_task(stack).unwrap());

    // 关闭 PC 电源
    let mut en_pc = board.en_pc;
    en_pc.set_low();

    // 按需启动板级硬件自检/压测任务 (由 Cargo features 控制)
    test::spawn_tests!(spawner, stack, board);

    loop {
        info!("heartbeat");
        Timer::after_millis(1000).await;
    }
}
