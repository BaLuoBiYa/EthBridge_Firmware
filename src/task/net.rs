//! 以太网协议栈后台任务

use defmt::info;
use embassy_net::{Runner, Stack};

use crate::board::EthDevice;

#[embassy_executor::task]
pub async fn net_task(mut runner: Runner<'static, EthDevice>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
pub async fn net_status_task(stack: Stack<'static>) {
    stack.wait_config_up().await;
    if let Some(cfg) = stack.config_v4() {
        info!("ETH IPv4 ready: {}", cfg.address);
    }
    loop {
        info!("ETH waiting for link up...");
        stack.wait_link_up().await;
        info!("ETH link UP!");
        stack.wait_link_down().await;
        info!("ETH link DOWN!");
    }
}
