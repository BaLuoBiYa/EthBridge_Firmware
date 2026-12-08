//! 极简可移植二层以太网外设透传层
//!
//! ## 工作机制
//! 1. **多 `EtherType` 优先级隔离**：通过独立的 `EtherType`（`0x88B5` 实时高优、`0x88B6` 普通数据、
//!    `0x88B7` 配置发现）在链路层直接分流，方便 Linux 上位机绑定不同 Socket / 接口分类处理。
//! 2. **板级无关动态注册**：各外设任务启动时调用 [`register`] 注册可读名称（如 `"usart1:rs485"`），
//!    自动获得递增的 1B `ch_id` 与专属收发句柄 [`Port`]。移植到不同板卡时无需手改通道枚举。
//! 3. **配置帧自动名字发现**：Linux 上位机上电发送一帧 `0x88B7 (Config) + CH_SYSTEM(0xFF)` 查询请求，
//!    底层 `runner` 自动回复完整 `(ch_id, ethertype, "name:type")` 映射表。
//! 4. **数据帧定长极速转发**：实时收发仅携带 1 字节 `ch_id`（帧头固定 20B，载荷 4 字节对齐），
//!    接收端 `O(1)` 数组下标直接分发，发送端 `HighPrio`（EtherCAT）严格优先抢占。

#![forbid(unsafe_code)]
#![allow(dead_code)]

pub mod frame;
pub mod json;
pub mod proto;
pub mod runner;

use defmt::info;

#[allow(unused_imports)]
pub use self::frame::{
    BROADCAST_MAC, CH_SYSTEM, ChannelDesc, ETHERTYPE_CONFIG, ETHERTYPE_HIGH_PRIO,
    ETHERTYPE_NORMAL, FrameKind, FrameView, MAX_PAYLOAD_LEN, MacAddr, TOTAL_HDR_LEN,
};
#[allow(unused_imports)]
pub use self::runner::{
    ChannelStats, ConfigReceiver, MAX_CHANNELS, NodeNetStats, Packet, RxReceiver, channel_stats,
    flush_channel, net_stats, reset_channel_stats, reset_net_stats, run,
};
use self::runner::{LINK_WATCH, LOCAL_WATCH, PEER_WATCH, enqueue_tx, try_enqueue_tx};

/// 已注册的外设透传端口句柄（轻量 `Copy`，绑定了自动分配的 `ch_id` 与默认优先级）
#[derive(Clone, Copy)]
pub struct Port {
    ch_id: u8,
    kind: FrameKind,
    rx: RxReceiver,
}

impl Port {
    /// 获取分配到的 1 字节通道 ID
    #[inline]
    pub const fn id(&self) -> u8 {
        self.ch_id
    }

    /// 获取该端口默认的帧分类 (`Normal` 或 `HighPrio`)
    #[inline]
    pub const fn kind(&self) -> FrameKind {
        self.kind
    }

    /// 获取该端口默认使用的以太网 `EtherType` (`0x88B5` 或 `0x88B6`)
    #[inline]
    pub const fn ethertype(&self) -> u16 {
        self.kind.ethertype()
    }

    /// 异步等待接收一帧发往本外设的数据
    #[inline]
    pub async fn recv(&self) -> Packet {
        self.rx.receive().await
    }

    /// 非阻塞尝试读取一帧发往本外设的数据
    #[inline]
    pub fn try_recv(&self) -> Option<Packet> {
        self.rx.try_receive().ok()
    }

    /// 向默认对端（Linux 上位机）异步发送外设数据
    #[inline]
    pub async fn send(&self, payload: &[u8]) -> bool {
        enqueue_tx(None, self.kind, self.ch_id, payload).await
    }

    /// 指定目的 MAC 地址异步发送外设数据
    #[inline]
    pub async fn send_to(&self, dst_mac: MacAddr, payload: &[u8]) -> bool {
        enqueue_tx(Some(dst_mac), self.kind, self.ch_id, payload).await
    }

    /// 非阻塞尝试发送外设数据（适合硬实时周期任务）
    #[inline]
    pub fn try_send(&self, payload: &[u8]) -> bool {
        try_enqueue_tx(None, self.kind, self.ch_id, payload)
    }
}

/// 注册一个外设透传通道（`name` 约定格式 `"<外设名>:<类型>"`，如 `"usart1:rs485"`、`"lan9252:ecat"`）
#[inline]
pub fn register(kind: FrameKind, name: &'static str) -> Port {
    let (ch_id, rx) = runner::register_channel(kind, name);
    Port { ch_id, kind, rx }
}

/// 获取全局配置帧接收端（处理上位机下发给各 `ch_id` 的波特率/参数配置指令）
#[inline]
pub fn config_receiver() -> ConfigReceiver {
    runner::config_receiver()
}

/// 按 `ch_id` 反查外设通道描述信息（含 `"<外设名>:<类型>"`）
#[inline]
pub fn channel_desc(ch_id: u8) -> Option<ChannelDesc> {
    runner::channel_desc(ch_id)
}

/// 发送配置帧或应答帧 (`FrameKind::Config`)
#[inline]
pub async fn send_config(ch_id: u8, payload: &[u8]) -> bool {
    enqueue_tx(None, FrameKind::Config, ch_id, payload).await
}

/// 指定目标 MAC 发送任意帧
#[inline]
pub async fn send_raw(dst_mac: MacAddr, kind: FrameKind, ch_id: u8, payload: &[u8]) -> bool {
    enqueue_tx(Some(dst_mac), kind, ch_id, payload).await
}

/// 获取本机网卡生效的唯一硬件 MAC 地址（等待 `runner` 启动后返回）
pub async fn wait_local_mac() -> MacAddr {
    let mut rx = LOCAL_WATCH.receiver().unwrap();
    rx.get().await
}

/// 当前物理网线是否已连接
#[inline]
pub fn is_link_up() -> bool {
    LINK_WATCH.try_get().unwrap_or(false)
}

/// 当前已自动学习到的 Linux 上位机单播 MAC 地址
#[inline]
pub fn peer_mac() -> Option<MacAddr> {
    PEER_WATCH.try_get().flatten()
}

/// 异步等待网口 `Link Up`
pub async fn wait_link_up() {
    let mut rx = LINK_WATCH.receiver().unwrap();
    rx.get_and(|&up| up).await;
}

/// 异步等待网口 `Link Down`
pub async fn wait_link_down() {
    let mut rx = LINK_WATCH.receiver().unwrap();
    rx.get_and(|&up| !up).await;
}

/// 异步等待学习到对端上位机 MAC 地址
pub async fn wait_peer_mac() -> MacAddr {
    let mut rx = PEER_WATCH.receiver().unwrap();
    rx.get_and(|m| m.is_some()).await.unwrap()
}

/// 打印 MAC 地址辅助函数
pub fn log_mac(label: &str, mac: MacAddr) {
    info!(
        "{}: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
        label, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );
}
