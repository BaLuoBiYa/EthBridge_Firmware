//! 二层以太网收发调度任务：O(1) 通道索引分发 + 双优先级发送 + 自动通道发现应答

use core::cell::RefCell;
use core::future::poll_fn;
use core::pin::pin;
use core::task::Poll;

use embassy_net_driver::{Driver, HardwareAddress, LinkState, RxToken, TxToken};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{Channel, Receiver};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Timer};

use super::frame::{
    BROADCAST_MAC, CH_SYSTEM, ChannelDesc, FrameKind, MAX_PAYLOAD_LEN, MacAddr, TOTAL_HDR_LEN,
    decode, encode, encode_discovery_rsp, is_discovery_req, is_unicast_mac,
};

/// 单块板卡最大支持注册的外设通道数 (`ch_id` 范围 `0..MAX_CHANNELS`)
pub const MAX_CHANNELS: usize = 12;
/// 单个外设通道接收队列深度
pub const RX_QUEUE_DEPTH: usize = 4;
/// 配置帧接收队列深度
pub const CONFIG_QUEUE_DEPTH: usize = 4;

const TX_HIGH_DEPTH: usize = 4;
const TX_NORM_DEPTH: usize = 8;
const LINK_POLL_INTERVAL: Duration = Duration::from_millis(250);
const RX_POLL_BUDGET: usize = 16;

/// 队列中传递的定长对齐数据包（`payload_buf` 位于偏移 12B，天然 4 字节对齐）
#[repr(C, align(4))]
#[derive(Clone)]
pub struct Packet {
    pub(super) peer_mac: MacAddr,
    pub(super) kind: FrameKind,
    pub(super) payload_len: u16,
    pub(super) ch_id: u8,
    _pad: u8,
    pub(super) payload_buf: [u8; MAX_PAYLOAD_LEN],
}

const _: () = assert!(core::mem::offset_of!(Packet, payload_buf) == 12);

impl Packet {
    pub(super) fn new(
        peer_mac: MacAddr,
        kind: FrameKind,
        ch_id: u8,
        payload: &[u8],
    ) -> Option<Self> {
        if payload.len() > MAX_PAYLOAD_LEN {
            return None;
        }
        let mut pkt = Self {
            peer_mac,
            kind,
            payload_len: payload.len() as u16,
            ch_id,
            _pad: 0,
            payload_buf: [0; MAX_PAYLOAD_LEN],
        };
        pkt.payload_buf[..payload.len()].copy_from_slice(payload);
        Some(pkt)
    }

    /// 对端 MAC（接收包为发送方源 MAC）
    #[inline]
    pub const fn src_mac(&self) -> MacAddr {
        self.peer_mac
    }

    /// 帧分类 (`HighPrio` / `Normal` / `Config`)
    #[inline]
    pub const fn kind(&self) -> FrameKind {
        self.kind
    }

    /// 对应的以太网 `EtherType` (`0x88B5` / `0x88B6` / `0x88B7`)
    #[inline]
    pub const fn ethertype(&self) -> u16 {
        self.kind.ethertype()
    }

    /// 1 字节通道 ID (`0..MAX_CHANNELS` 或 `CH_SYSTEM`)
    #[inline]
    pub const fn ch_id(&self) -> u8 {
        self.ch_id
    }

    /// 查询该 `ch_id` 对应的注册名称（如 `"usart1:rs485"`）
    #[inline]
    pub fn channel_name(&self) -> Option<&'static str> {
        channel_desc(self.ch_id).map(|d| d.name)
    }

    /// 有效载荷切片（4 字节对齐）
    #[inline]
    pub fn payload(&self) -> &[u8] {
        &self.payload_buf[..usize::from(self.payload_len)]
    }
}

pub type RxReceiver = Receiver<'static, CriticalSectionRawMutex, Packet, RX_QUEUE_DEPTH>;
pub type ConfigReceiver = Receiver<'static, CriticalSectionRawMutex, Packet, CONFIG_QUEUE_DEPTH>;

struct Registry {
    count: usize,
    entries: [Option<ChannelDesc>; MAX_CHANNELS],
}

impl Registry {
    const fn new() -> Self {
        Self {
            count: 0,
            entries: [None; MAX_CHANNELS],
        }
    }
}

static REGISTRY: Mutex<CriticalSectionRawMutex, RefCell<Registry>> =
    Mutex::new(RefCell::new(Registry::new()));

static TX_HIGH: Channel<CriticalSectionRawMutex, Packet, TX_HIGH_DEPTH> = Channel::new();
static TX_NORM: Channel<CriticalSectionRawMutex, Packet, TX_NORM_DEPTH> = Channel::new();
static TX_WAKER: AtomicWaker = AtomicWaker::new();

static RX_CHANNELS: [Channel<CriticalSectionRawMutex, Packet, RX_QUEUE_DEPTH>; MAX_CHANNELS] =
    [const { Channel::new() }; MAX_CHANNELS];
static RX_CONFIG: Channel<CriticalSectionRawMutex, Packet, CONFIG_QUEUE_DEPTH> = Channel::new();

pub(super) static LOCAL_WATCH: Watch<CriticalSectionRawMutex, MacAddr, 2> = Watch::new();
pub(super) static LINK_WATCH: Watch<CriticalSectionRawMutex, bool, 4> = Watch::new_with(false);
pub(super) static PEER_WATCH: Watch<CriticalSectionRawMutex, Option<MacAddr>, 4> =
    Watch::new_with(None);

/// 注册一个板载外设通道（如 `register(FrameKind::Normal, "usart1:rs485")`），自动分配 `ch_id`
pub(super) fn register_channel(kind: FrameKind, name: &'static str) -> (u8, RxReceiver) {
    assert!(
        kind != FrameKind::Config,
        "use net::config_receiver() for Config frames"
    );
    assert!(!name.is_empty(), "channel name cannot be empty");

    let ch_id = REGISTRY.lock(|cell| {
        let mut reg = cell.borrow_mut();
        let slot = reg.count;
        assert!(slot < MAX_CHANNELS, "net: exceeded MAX_CHANNELS");
        let id = slot as u8;
        reg.entries[slot] = Some(ChannelDesc {
            ch_id: id,
            kind,
            name,
        });
        reg.count = slot + 1;
        id
    });

    (ch_id, RX_CHANNELS[usize::from(ch_id)].receiver())
}

/// 获取全局配置帧接收队列句柄（接收除通道表自动发现外的所有 `FrameKind::Config` 报文）
#[inline]
pub(super) fn config_receiver() -> ConfigReceiver {
    RX_CONFIG.receiver()
}

/// 按 `ch_id` 查询已注册的外设通道描述信息
pub(super) fn channel_desc(ch_id: u8) -> Option<ChannelDesc> {
    let idx = usize::from(ch_id);
    if idx >= MAX_CHANNELS {
        return None;
    }
    REGISTRY.lock(|cell| cell.borrow().entries[idx])
}

pub(super) async fn enqueue_tx(
    dst_mac: Option<MacAddr>,
    kind: FrameKind,
    ch_id: u8,
    payload: &[u8],
) -> bool {
    let target = dst_mac
        .or_else(|| PEER_WATCH.try_get().flatten())
        .unwrap_or(BROADCAST_MAC);
    let Some(pkt) = Packet::new(target, kind, ch_id, payload) else {
        return false;
    };

    match kind {
        FrameKind::HighPrio => TX_HIGH.send(pkt).await,
        FrameKind::Normal | FrameKind::Config => TX_NORM.send(pkt).await,
    }
    TX_WAKER.wake();
    true
}

pub(super) fn try_enqueue_tx(
    dst_mac: Option<MacAddr>,
    kind: FrameKind,
    ch_id: u8,
    payload: &[u8],
) -> bool {
    let target = dst_mac
        .or_else(|| PEER_WATCH.try_get().flatten())
        .unwrap_or(BROADCAST_MAC);
    let Some(pkt) = Packet::new(target, kind, ch_id, payload) else {
        return false;
    };

    let ok = match kind {
        FrameKind::HighPrio => TX_HIGH.try_send(pkt).is_ok(),
        FrameKind::Normal | FrameKind::Config => TX_NORM.try_send(pkt).is_ok(),
    };
    if ok {
        TX_WAKER.wake();
    }
    ok
}

/// 构建并排入通道发现应答帧
fn reply_discovery(dst_mac: MacAddr) {
    let mut pkt = Packet {
        peer_mac: dst_mac,
        kind: FrameKind::Config,
        payload_len: 0,
        ch_id: CH_SYSTEM,
        _pad: 0,
        payload_buf: [0; MAX_PAYLOAD_LEN],
    };

    let len = REGISTRY.lock(|cell| {
        let reg = cell.borrow();
        let iter = reg.entries[..reg.count].iter().filter_map(|&e| e);
        encode_discovery_rsp(&mut pkt.payload_buf, iter)
    });
    pkt.payload_len = len as u16;

    if TX_NORM.try_send(pkt).is_ok() {
        TX_WAKER.wake();
    }
}

/// 驱动网卡硬件 DMA 收发的主循环
pub async fn run<D: Driver>(mut driver: D) -> ! {
    let local_mac = match driver.hardware_address() {
        HardwareAddress::Ethernet(mac) => mac,
        _ => panic!("net requires Ethernet driver"),
    };
    LOCAL_WATCH.sender().send(local_mac);
    let mut next_link_poll = Instant::MIN;
    let mut link_up = false;

    poll_fn(|cx| {
        TX_WAKER.register(cx.waker());

        // 1. 节流检测物理网线状态 (250ms)
        let now = Instant::now();
        if now >= next_link_poll {
            let up = driver.link_state(cx) == LinkState::Up;
            next_link_poll = now + LINK_POLL_INTERVAL;
            if up != link_up {
                link_up = up;
                if !up {
                    PEER_WATCH.sender().send(None);
                }
                LINK_WATCH.sender().send(up);
            }
        }
        if pin!(Timer::at(next_link_poll)).poll(cx).is_ready() {
            cx.waker().wake_by_ref();
        }

        // 2. 收包：解码 -> 自动学习上位机 MAC -> 发现请求自动回复 / O(1) 索引投递
        let mut rx_cnt = 0usize;
        while rx_cnt < RX_POLL_BUDGET {
            let Some((rx_tok, _)) = driver.receive(cx) else {
                break;
            };
            rx_tok.consume(|raw| {
                let Some(frame) = decode(raw, local_mac) else {
                    return;
                };

                if is_unicast_mac(frame.src_mac)
                    && PEER_WATCH.try_get().flatten() != Some(frame.src_mac)
                {
                    PEER_WATCH.sender().send(Some(frame.src_mac));
                }

                // Linux 查询外设通道表：底层自动回复，无需业务层介入
                if is_discovery_req(&frame) {
                    reply_discovery(frame.src_mac);
                    return;
                }

                // 其余配置帧统一投入 RX_CONFIG 队列
                if frame.kind == FrameKind::Config {
                    if let Some(pkt) =
                        Packet::new(frame.src_mac, frame.kind, frame.ch_id, frame.payload)
                    {
                        let _ = RX_CONFIG.try_send(pkt);
                    }
                    return;
                }

                // 普通透传与高优实时帧：直接按 1B `ch_id` 进行 O(1) 数组寻址投递
                let idx = usize::from(frame.ch_id);
                let registered =
                    idx < MAX_CHANNELS && REGISTRY.lock(|c| c.borrow().entries[idx].is_some());
                if registered
                    && let Some(pkt) =
                        Packet::new(frame.src_mac, frame.kind, frame.ch_id, frame.payload)
                {
                    if frame.kind == FrameKind::HighPrio && RX_CHANNELS[idx].is_full() {
                        let _ = RX_CHANNELS[idx].try_receive();
                    }
                    let _ = RX_CHANNELS[idx].try_send(pkt);
                }
            });
            rx_cnt += 1;
        }
        if rx_cnt == RX_POLL_BUDGET {
            cx.waker().wake_by_ref();
        }

        // 3. 发包：严格优先排空 TX_HIGH (EtherCAT)，再发 TX_NORM
        while !TX_HIGH.is_empty() || !TX_NORM.is_empty() {
            let Some(tx_tok) = driver.transmit(cx) else {
                break;
            };
            let pkt = TX_HIGH.try_receive().or_else(|_| TX_NORM.try_receive());
            let Ok(pkt) = pkt else {
                break;
            };

            let total_len = TOTAL_HDR_LEN + usize::from(pkt.payload_len);
            tx_tok.consume(total_len, |dma_buf| {
                let _ = encode(
                    dma_buf,
                    pkt.peer_mac,
                    local_mac,
                    pkt.kind,
                    pkt.ch_id,
                    pkt.payload(),
                );
            });
        }

        Poll::<()>::Pending
    })
    .await;

    unreachable!()
}
