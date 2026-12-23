//! 二层以太网链路时延与吞吐基准测试任务
//!
//! 启动后可通过 Linux 发送发现帧 (`EtherType=0x88B7, ChId=0xFF, Payload=[0x01]`) 动态获取以下三个通道的 `ch_id`：
//! - `"bench:echo"` (`FrameKind::HighPrio`, `0x88B5`): 二层高优回环测试（RTT 时延与抖动）
//! - `"bench:sink"` (`FrameKind::Normal`, `0x88B6`): 二层下行吞吐压测（Linux -> STM32）
//! - `"bench:source"` (`FrameKind::Normal`, `0x88B6`): 二层上行吞吐压测（首字节非 0 启动打流，`0` 停止）

use defmt::info;

use crate::net::{self, FrameKind, MAX_PAYLOAD_LEN};

pub const NAME_ECHO: &str = "bench:echo";
pub const NAME_SINK: &str = "bench:sink";
pub const NAME_SOURCE: &str = "bench:source";

#[embassy_executor::task]
pub async fn l2_echo_task() -> ! {
    let port = net::register(FrameKind::HighPrio, NAME_ECHO);
    info!(
        "net_bench: {} registered as ch_id={}, ethertype=0x{:04x}",
        NAME_ECHO,
        port.id(),
        port.ethertype()
    );

    loop {
        let pkt = port.recv().await;
        port.send_to(pkt.src_mac(), pkt.payload()).await;
    }
}

#[embassy_executor::task]
pub async fn l2_rx_sink_task() -> ! {
    let port = net::register(FrameKind::Normal, NAME_SINK);
    info!(
        "net_bench: {} registered as ch_id={}, ethertype=0x{:04x}",
        NAME_SINK,
        port.id(),
        port.ethertype()
    );

    loop {
        let _ = port.recv().await;
    }
}

#[embassy_executor::task]
pub async fn l2_tx_source_task() -> ! {
    let port = net::register(FrameKind::Normal, NAME_SOURCE);
    let payload = [0xA5u8; MAX_PAYLOAD_LEN];
    info!(
        "net_bench: {} registered as ch_id={}, ethertype=0x{:04x}",
        NAME_SOURCE,
        port.id(),
        port.ethertype()
    );

    loop {
        let trigger = port.recv().await;
        if trigger.payload().first() == Some(&0) {
            continue;
        }
        let target_mac = trigger.src_mac();

        info!("net_bench: source streaming started");
        while net::is_link_up() {
            if let Some(cmd) = port.try_recv()
                && cmd.payload().first() == Some(&0)
            {
                break;
            }
            if !port.send_to(target_mac, &payload).await {
                break;
            }
        }
        info!("net_bench: source streaming stopped");
    }
}

pub fn spawn(spawner: embassy_executor::Spawner) {
    spawner.spawn(l2_echo_task().unwrap());
    spawner.spawn(l2_rx_sink_task().unwrap());
    spawner.spawn(l2_tx_source_task().unwrap());
}
