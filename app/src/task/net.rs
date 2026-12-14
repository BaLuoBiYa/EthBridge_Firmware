//! 二层以太网后台驱动任务与链路状态日志

use defmt::info;

use crate::{board::EthDevice, net, task::led};

#[embassy_executor::task]
pub async fn net_task(eth: EthDevice) -> ! {
    net::run(eth).await
}

#[embassy_executor::task]
pub async fn net_status_task() -> ! {
    let local_mac = net::wait_local_mac().await;
    net::log_mac("ETH L2 local MAC", local_mac);
    info!(
        "ETH L2 EtherTypes: HighPrio=0x{:04x}, Normal=0x{:04x}, Config=0x{:04x}",
        net::ETHERTYPE_HIGH_PRIO,
        net::ETHERTYPE_NORMAL,
        net::ETHERTYPE_CONFIG,
    );

    loop {
        led::set_link_up(false);
        info!("ETH waiting for link up...");
        net::wait_link_up().await;
        led::set_link_up(true);
        info!("ETH link UP!");

        embassy_futures::select::select(
            async {
                let peer = net::wait_peer_mac().await;
                net::log_mac("ETH L2 peer MAC learned", peer);
                net::wait_link_down().await;
            },
            net::wait_link_down(),
        )
        .await;

        led::set_link_up(false);
        info!("ETH link DOWN!");
    }
}
