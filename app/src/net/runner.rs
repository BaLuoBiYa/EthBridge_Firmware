//! 二层以太网收发调度任务：O(1) 通道索引分发 + 双优先级发送 + 自动通道发现应答

use core::{cell::RefCell, future::poll_fn, pin::pin, task::Poll};

use embassy_net_driver::{Driver, HardwareAddress, LinkState, RxToken, TxToken};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::{Channel, Receiver},
    waitqueue::AtomicWaker,
    watch::Watch,
};
use embassy_time::{Duration, Instant, Timer};

use super::{
    frame::{
        ChannelDesc, DecodeError, FrameKind, MAX_PAYLOAD_LEN, MacAddr, TOTAL_HDR_LEN, decode,
        encode, is_unicast_mac,
    },
    proto::{CTRL_HDR_LEN, FLAG_WRITE, ROLE_MASK, ROLE_REQ},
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

/// `0x0006` `NODE_NET_STATS` 三平面全局统计快照（小端编码固定 `40B`）
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NodeNetStats {
    pub high_rx_frames: u32,
    pub high_tx_frames: u32,
    pub norm_rx_frames: u32,
    pub norm_tx_frames: u32,
    pub cfg_rx_frames: u32,
    pub cfg_tx_frames: u32,
    pub high_overwrite_cnt: u32,
    pub rx_drop_cnt: u32,
    pub tx_drop_cnt: u32,
    pub bad_frame_cnt: u32,
}

impl NodeNetStats {
    pub const WIRE_LEN: usize = 40;

    pub const fn new() -> Self {
        Self {
            high_rx_frames: 0,
            high_tx_frames: 0,
            norm_rx_frames: 0,
            norm_tx_frames: 0,
            cfg_rx_frames: 0,
            cfg_tx_frames: 0,
            high_overwrite_cnt: 0,
            rx_drop_cnt: 0,
            tx_drop_cnt: 0,
            bad_frame_cnt: 0,
        }
    }

    pub fn write_le_bytes(&self, out: &mut [u8]) -> usize {
        out[0..4].copy_from_slice(&self.high_rx_frames.to_le_bytes());
        out[4..8].copy_from_slice(&self.high_tx_frames.to_le_bytes());
        out[8..12].copy_from_slice(&self.norm_rx_frames.to_le_bytes());
        out[12..16].copy_from_slice(&self.norm_tx_frames.to_le_bytes());
        out[16..20].copy_from_slice(&self.cfg_rx_frames.to_le_bytes());
        out[20..24].copy_from_slice(&self.cfg_tx_frames.to_le_bytes());
        out[24..28].copy_from_slice(&self.high_overwrite_cnt.to_le_bytes());
        out[28..32].copy_from_slice(&self.rx_drop_cnt.to_le_bytes());
        out[32..36].copy_from_slice(&self.tx_drop_cnt.to_le_bytes());
        out[36..40].copy_from_slice(&self.bad_frame_cnt.to_le_bytes());
        Self::WIRE_LEN
    }
}

/// `0x0103` `CH_STATS` 单通道传输层统计快照（小端编码固定 `32B`）
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ChannelStats {
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_frames: u32,
    pub tx_frames: u32,
    pub rx_drop_cnt: u32,
    pub tx_drop_cnt: u32,
}

impl ChannelStats {
    pub const WIRE_LEN: usize = 32;

    pub const fn new() -> Self {
        Self {
            rx_bytes: 0,
            tx_bytes: 0,
            rx_frames: 0,
            tx_frames: 0,
            rx_drop_cnt: 0,
            tx_drop_cnt: 0,
        }
    }

    pub fn write_le_bytes(&self, out: &mut [u8]) -> usize {
        out[0..8].copy_from_slice(&self.rx_bytes.to_le_bytes());
        out[8..16].copy_from_slice(&self.tx_bytes.to_le_bytes());
        out[16..20].copy_from_slice(&self.rx_frames.to_le_bytes());
        out[20..24].copy_from_slice(&self.tx_frames.to_le_bytes());
        out[24..28].copy_from_slice(&self.rx_drop_cnt.to_le_bytes());
        out[28..32].copy_from_slice(&self.tx_drop_cnt.to_le_bytes());
        Self::WIRE_LEN
    }
}

struct StatsStore {
    net: NodeNetStats,
    ch: [ChannelStats; MAX_CHANNELS],
}

impl StatsStore {
    const fn new() -> Self {
        Self {
            net: NodeNetStats::new(),
            ch: [ChannelStats::new(); MAX_CHANNELS],
        }
    }
}

static STATS: Mutex<CriticalSectionRawMutex, RefCell<StatsStore>> =
    Mutex::new(RefCell::new(StatsStore::new()));

/// 读取三平面全局收发统计快照
pub fn net_stats() -> NodeNetStats {
    STATS.lock(|cell| cell.borrow().net)
}

/// 清零三平面全局收发统计
pub fn reset_net_stats() {
    STATS.lock(|cell| cell.borrow_mut().net = NodeNetStats::new());
}

/// 读取指定通道传输层收发统计快照
pub fn channel_stats(ch_id: u8) -> ChannelStats {
    let idx = usize::from(ch_id);
    if idx >= MAX_CHANNELS {
        return ChannelStats::new();
    }
    STATS.lock(|cell| cell.borrow().ch[idx])
}

/// 清零指定通道传输层收发统计
pub fn reset_channel_stats(ch_id: u8) {
    let idx = usize::from(ch_id);
    if idx < MAX_CHANNELS {
        STATS.lock(|cell| cell.borrow_mut().ch[idx] = ChannelStats::new());
    }
}

fn purge_tx_channel<const N: usize>(
    ch: &Channel<CriticalSectionRawMutex, Packet, N>,
    ch_id: u8,
) -> u32 {
    let total = ch.len();
    let mut purged = 0u32;
    for _ in 0..total {
        let Ok(pkt) = ch.try_receive() else {
            break;
        };
        if pkt.ch_id == ch_id && pkt.kind != FrameKind::Config {
            purged = purged.wrapping_add(1);
        } else {
            let _ = ch.try_send(pkt);
        }
    }
    purged
}

/// 清空指定通道在节点侧积压的软件收发队列，返回实际清除的数据帧数
pub fn flush_channel(ch_id: u8, flush_rx: bool, flush_tx: bool) -> u32 {
    let idx = usize::from(ch_id);
    if idx >= MAX_CHANNELS {
        return 0;
    }
    STATS.lock(|_| {
        let mut purged = 0u32;
        if flush_rx {
            while RX_CHANNELS[idx].try_receive().is_ok() {
                purged = purged.wrapping_add(1);
            }
        }
        if flush_tx {
            purged = purged.wrapping_add(purge_tx_channel(&TX_HIGH, ch_id));
            purged = purged.wrapping_add(purge_tx_channel(&TX_NORM, ch_id));
        }
        purged
    })
}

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
    let Some(target) = dst_mac.or_else(|| PEER_WATCH.try_get().flatten()) else {
        return false;
    };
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
    let Some(target) = dst_mac.or_else(|| PEER_WATCH.try_get().flatten()) else {
        return false;
    };
    let Some(pkt) = Packet::new(target, kind, ch_id, payload) else {
        return false;
    };

    let ok = match kind {
        FrameKind::HighPrio => TX_HIGH.try_send(pkt).is_ok(),
        FrameKind::Normal | FrameKind::Config => TX_NORM.try_send(pkt).is_ok(),
    };
    if ok {
        TX_WAKER.wake();
    } else {
        STATS.lock(|cell| {
            let mut st = cell.borrow_mut();
            st.net.tx_drop_cnt = st.net.tx_drop_cnt.wrapping_add(1);
            let idx = usize::from(ch_id);
            if kind != FrameKind::Config && idx < MAX_CHANNELS {
                st.ch[idx].tx_drop_cnt = st.ch[idx].tx_drop_cnt.wrapping_add(1);
            }
        });
    }
    ok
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
                let frame = match decode(raw, local_mac) {
                    Ok(f) => f,
                    Err(DecodeError::Ignored) => return,
                    Err(DecodeError::BadFrame) => {
                        STATS.lock(|cell| {
                            let mut st = cell.borrow_mut();
                            st.net.bad_frame_cnt = st.net.bad_frame_cnt.wrapping_add(1);
                        });
                        return;
                    }
                };

                // 0x88B7 控制面：校验 8B 控制子头与 REQ 角色，按 Write 位学习对端单播 MAC，投入 RX_CONFIG
                if frame.kind == FrameKind::Config {
                    if frame.payload.len() < CTRL_HDR_LEN {
                        STATS.lock(|cell| {
                            let mut st = cell.borrow_mut();
                            st.net.bad_frame_cnt = st.net.bad_frame_cnt.wrapping_add(1);
                        });
                        return;
                    }
                    let ctrl_word = u16::from_le_bytes([frame.payload[0], frame.payload[1]]);
                    if (ctrl_word & ROLE_MASK) != ROLE_REQ {
                        STATS.lock(|cell| {
                            let mut st = cell.borrow_mut();
                            st.net.bad_frame_cnt = st.net.bad_frame_cnt.wrapping_add(1);
                        });
                        return;
                    }
                    if (ctrl_word & FLAG_WRITE) != 0
                        && is_unicast_mac(frame.src_mac)
                        && PEER_WATCH.try_get().flatten() != Some(frame.src_mac)
                    {
                        PEER_WATCH.sender().send(Some(frame.src_mac));
                    }

                    if let Some(pkt) =
                        Packet::new(frame.src_mac, frame.kind, frame.ch_id, frame.payload)
                    {
                        let accepted = RX_CONFIG.try_send(pkt).is_ok();
                        STATS.lock(|cell| {
                            let mut st = cell.borrow_mut();
                            if accepted {
                                st.net.cfg_rx_frames = st.net.cfg_rx_frames.wrapping_add(1);
                            } else {
                                st.net.rx_drop_cnt = st.net.rx_drop_cnt.wrapping_add(1);
                            }
                        });
                    }
                    return;
                }

                // 0x88B5 / 0x88B6 数据面：自动学习对端单播 MAC，并按 1B `ch_id` 进行 O(1) 数组寻址投递
                if is_unicast_mac(frame.src_mac)
                    && PEER_WATCH.try_get().flatten() != Some(frame.src_mac)
                {
                    PEER_WATCH.sender().send(Some(frame.src_mac));
                }

                let idx = usize::from(frame.ch_id);
                let registered =
                    idx < MAX_CHANNELS && REGISTRY.lock(|c| c.borrow().entries[idx].is_some());
                if !registered {
                    STATS.lock(|cell| {
                        let mut st = cell.borrow_mut();
                        st.net.rx_drop_cnt = st.net.rx_drop_cnt.wrapping_add(1);
                    });
                    return;
                }

                let payload_bytes = frame.payload.len() as u64;
                if let Some(pkt) =
                    Packet::new(frame.src_mac, frame.kind, frame.ch_id, frame.payload)
                {
                    let mut overwritten = false;
                    if frame.kind == FrameKind::HighPrio && RX_CHANNELS[idx].is_full() {
                        overwritten = RX_CHANNELS[idx].try_receive().is_ok();
                    }
                    let accepted = RX_CHANNELS[idx].try_send(pkt).is_ok();
                    STATS.lock(|cell| {
                        let mut st = cell.borrow_mut();
                        if accepted {
                            match frame.kind {
                                FrameKind::HighPrio => {
                                    st.net.high_rx_frames = st.net.high_rx_frames.wrapping_add(1);
                                }
                                FrameKind::Normal => {
                                    st.net.norm_rx_frames = st.net.norm_rx_frames.wrapping_add(1);
                                }
                                FrameKind::Config => {}
                            }
                            if overwritten {
                                st.net.high_overwrite_cnt =
                                    st.net.high_overwrite_cnt.wrapping_add(1);
                                st.ch[idx].rx_drop_cnt = st.ch[idx].rx_drop_cnt.wrapping_add(1);
                            }
                            st.ch[idx].rx_frames = st.ch[idx].rx_frames.wrapping_add(1);
                            st.ch[idx].rx_bytes = st.ch[idx].rx_bytes.wrapping_add(payload_bytes);
                        } else {
                            st.net.rx_drop_cnt = st.net.rx_drop_cnt.wrapping_add(1);
                            st.ch[idx].rx_drop_cnt = st.ch[idx].rx_drop_cnt.wrapping_add(1);
                        }
                    });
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

            STATS.lock(|cell| {
                let mut st = cell.borrow_mut();
                let idx = usize::from(pkt.ch_id);
                let bytes = u64::from(pkt.payload_len);
                match pkt.kind {
                    FrameKind::HighPrio => {
                        st.net.high_tx_frames = st.net.high_tx_frames.wrapping_add(1);
                        if idx < MAX_CHANNELS {
                            st.ch[idx].tx_frames = st.ch[idx].tx_frames.wrapping_add(1);
                            st.ch[idx].tx_bytes = st.ch[idx].tx_bytes.wrapping_add(bytes);
                        }
                    }
                    FrameKind::Normal => {
                        st.net.norm_tx_frames = st.net.norm_tx_frames.wrapping_add(1);
                        if idx < MAX_CHANNELS {
                            st.ch[idx].tx_frames = st.ch[idx].tx_frames.wrapping_add(1);
                            st.ch[idx].tx_bytes = st.ch[idx].tx_bytes.wrapping_add(bytes);
                        }
                    }
                    FrameKind::Config => {
                        st.net.cfg_tx_frames = st.net.cfg_tx_frames.wrapping_add(1);
                    }
                }
            });
        }

        Poll::<()>::Pending
    })
    .await;

    unreachable!()
}
