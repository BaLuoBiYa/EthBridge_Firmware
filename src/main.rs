#![no_std]
#![no_main]

mod board;

use cortex_m::singleton;
use defmt::*;
use embassy_executor::Spawner;
use embassy_net::{Config as NetConfig, Ipv4Address, Ipv4Cidr, Runner, Stack, StackResources, StaticConfigV4};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, board::EthDevice>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_status_task(stack: Stack<'static>) {
    stack.wait_config_up().await;
    if let Some(cfg) = stack.config_v4() {
        info!("ETH IPv4 ready: {}", cfg.address);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let board = board::init();
    info!("STM32H563RGT6 board initialized!");

    // 初始化以太网协议栈 (静态 IPv4)
    let net_config = NetConfig::ipv4_static(StaticConfigV4 {
        address: Ipv4Cidr::new(Ipv4Address::new(192, 168, 1, 12), 24),
        gateway: Some(Ipv4Address::new(192, 168, 1, 1)),
        dns_servers: Default::default(),
    });
    let resources = singleton!(: StackResources<4> = StackResources::new()).unwrap();
    let seed = 0x1234_5678_9abc_def0;
    let (stack, runner) = embassy_net::new(board.eth, net_config, resources, seed);

    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(net_status_task(stack).unwrap());

    loop {
        info!("heartbeat");
        Timer::after_millis(1000).await;
    }
}
