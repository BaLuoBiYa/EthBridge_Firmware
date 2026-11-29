//! 以太网链路稳定性、时延与吞吐率基准测试任务
//!
//! - UDP Echo (`:5000`): 测试 RTT 时延、抖动、丢包率与数据完整性
//! - TCP RX Sink (`:5001`): 测试 PC -> STM32 下行吞吐率
//! - TCP TX Source (`:5002`): 测试 STM32 -> PC 上行吞吐率

use defmt::{info, warn};
use embassy_net::Stack;
use embassy_net::tcp::TcpSocket;
use embassy_net::udp::{PacketMetadata, UdpSocket};

pub const UDP_ECHO_PORT: u16 = 5000;
pub const TCP_RX_SINK_PORT: u16 = 5001;
pub const TCP_TX_SOURCE_PORT: u16 = 5002;

#[embassy_executor::task]
pub async fn udp_echo_task(stack: Stack<'static>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 8];
    let mut tx_meta = [PacketMetadata::EMPTY; 8];
    let mut rx_buf = [0u8; 2048];
    let mut tx_buf = [0u8; 2048];
    let mut pkt_buf = [0u8; 1536];

    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    socket.bind(UDP_ECHO_PORT).unwrap();
    info!("net_bench: UDP echo listening on :{}", UDP_ECHO_PORT);

    loop {
        match socket.recv_from(&mut pkt_buf).await {
            Ok((n, meta)) => {
                if let Err(e) = socket.send_to(&pkt_buf[..n], meta.endpoint).await {
                    warn!("net_bench: udp send_to error: {:?}", e);
                }
            }
            Err(e) => {
                warn!("net_bench: udp recv_from error: {:?}", e);
            }
        }
    }
}

#[embassy_executor::task]
pub async fn tcp_rx_sink_task(stack: Stack<'static>) -> ! {
    let mut rx_buffer = [0u8; 16384];
    let mut tx_buffer = [0u8; 1024];
    let mut read_buf = [0u8; 4096];

    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        socket.set_timeout(Some(embassy_time::Duration::from_secs(10)));

        if let Err(e) = socket.accept(TCP_RX_SINK_PORT).await {
            warn!("net_bench: tcp sink accept error: {:?}", e);
            continue;
        }

        loop {
            match socket.read(&mut read_buf).await {
                Ok(0) => break,
                Ok(_) => {}
                Err(_) => break,
            }
        }
        socket.close();
    }
}

#[embassy_executor::task]
pub async fn tcp_tx_source_task(stack: Stack<'static>) -> ! {
    let mut rx_buffer = [0u8; 1024];
    let mut tx_buffer = [0u8; 16384];
    let payload = [0xA5u8; 4096];

    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        socket.set_timeout(Some(embassy_time::Duration::from_secs(10)));

        if let Err(e) = socket.accept(TCP_TX_SOURCE_PORT).await {
            warn!("net_bench: tcp source accept error: {:?}", e);
            continue;
        }

        loop {
            match socket.write(&payload).await {
                Ok(0) => break,
                Ok(_) => {}
                Err(_) => break,
            }
        }
        socket.abort();
    }
}
