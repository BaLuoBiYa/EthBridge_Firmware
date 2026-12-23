//! `0x88B7` 控制面路由与节点管理任务（协议常量与编解码位于 `net::proto`）

use core::cell::RefCell;

use cortex_m::peripheral::SCB;
use defmt::{info, warn};
use embassy_futures::select::{Either3, select3};
use embassy_stm32::uid;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_sync::channel::{Channel, Receiver, Sender};
use embassy_sync::watch::{self, Watch};
use embassy_time::{Duration, Instant, Timer};

use crate::net::{self, CH_SYSTEM, MAX_CHANNELS, MAX_PAYLOAD_LEN, Packet, proto::*};
use crate::task::{led, update};

// =============================================================================
// 按需外设 CFG 订阅路由表（零闲置 Packet 内存）与 OTA 专用队列
// =============================================================================

pub const CFG_QUEUE_DEPTH: usize = 2;
pub type CfgChannel = Channel<CriticalSectionRawMutex, Packet, CFG_QUEUE_DEPTH>;
pub type CfgSender = Sender<'static, CriticalSectionRawMutex, Packet, CFG_QUEUE_DEPTH>;
pub type CfgReceiver = Receiver<'static, CriticalSectionRawMutex, Packet, CFG_QUEUE_DEPTH>;

#[derive(Clone, Copy)]
struct CfgSlot {
    cap_flags: u16,
    tx: CfgSender,
}

static CFG_HANDLERS: Mutex<CriticalSectionRawMutex, RefCell<[Option<CfgSlot>; MAX_CHANNELS]>> =
    Mutex::new(RefCell::new([None; MAX_CHANNELS]));

static OTA_CFG_CH: CfgChannel = CfgChannel::new();

/// 为已注册的外设通道按需挂载 `CFG_*` 接收端（并同步声明其在 `NODE_DISCOVER` 中的 `cap_flags`）
pub fn register_cfg(ch_id: u8, cap_flags: u16, tx: CfgSender) {
    let idx = usize::from(ch_id);
    assert!(idx < MAX_CHANNELS, "ctrl: ch_id out of range");
    CFG_HANDLERS.lock(|cell| {
        cell.borrow_mut()[idx] = Some(CfgSlot { cap_flags, tx });
    });
}

/// 获取 OTA 专用 `CFG_BLOCK` 接收端（供 `task::update` 消费）
#[inline]
pub fn ota_receiver() -> CfgReceiver {
    OTA_CFG_CH.receiver()
}

// =============================================================================
// 节点运行态与核心 NODE 原语处理
// =============================================================================

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct NodeState {
    pub curr: u8,
    pub prev: u8,
    pub reason: u8,
}

impl NodeState {
    const fn new() -> Self {
        Self {
            curr: STATE_READY,
            prev: STATE_INIT,
            reason: REASON_BOOT,
        }
    }

    fn write_body(&self, out: &mut [u8]) -> usize {
        out[0] = self.curr;
        out[1] = self.prev;
        out[2] = self.reason;
        out[3] = 0;
        4
    }
}

#[derive(Clone, Copy)]
struct ChannelState {
    curr: u8,
    prev: u8,
}

impl ChannelState {
    const fn new() -> Self {
        Self {
            curr: CH_STATE_ENABLED,
            prev: CH_STATE_DISABLED,
        }
    }
}

static CH_STATES: Mutex<CriticalSectionRawMutex, RefCell<[ChannelState; MAX_CHANNELS]>> =
    Mutex::new(RefCell::new([ChannelState::new(); MAX_CHANNELS]));

/// 查询指定通道当前转发状态 (`CH_STATE_DISABLED / ENABLED / LOOPBACK`)
pub fn channel_state(ch_id: u8) -> u8 {
    let idx = usize::from(ch_id);
    if idx >= MAX_CHANNELS {
        return CH_STATE_DISABLED;
    }
    CH_STATES.lock(|cell| cell.borrow()[idx].curr)
}

/// 更新指定通道转发状态，返回 `(curr, prev)`
fn set_channel_state(ch_id: u8, target: u8) -> Option<(u8, u8)> {
    let idx = usize::from(ch_id);
    if idx >= MAX_CHANNELS || target > CH_STATE_LOOPBACK {
        return None;
    }
    Some(CH_STATES.lock(|cell| {
        let mut states = cell.borrow_mut();
        let s = &mut states[idx];
        s.prev = s.curr;
        s.curr = target;
        (s.curr, s.prev)
    }))
}

static NODE_STATE: Mutex<CriticalSectionRawMutex, RefCell<NodeState>> =
    Mutex::new(RefCell::new(NodeState::new()));

pub const SAFE_STOP_WATCHERS: usize = 8;
pub type SafeStopReceiver =
    watch::Receiver<'static, CriticalSectionRawMutex, u32, SAFE_STOP_WATCHERS>;

static SAFE_STOP_WATCH: Watch<CriticalSectionRawMutex, u32, SAFE_STOP_WATCHERS> =
    Watch::new_with(0);

/// 订阅节点进入 `STATE_SAFE_STOP` 的广播事件（每进入一次 `SAFE_STOP` 递增版本号）
pub fn subscribe_safe_stop() -> SafeStopReceiver {
    SAFE_STOP_WATCH
        .receiver()
        .expect("ctrl: exceeded SAFE_STOP_WATCHERS")
}

/// 获取当前节点运行态快照（可在任意任务中调用）
fn node_state() -> NodeState {
    NODE_STATE.lock(|cell| *cell.borrow())
}

/// 获取当前节点运行态编码值（`STATE_*`）
pub fn current_state() -> u8 {
    NODE_STATE.lock(|cell| cell.borrow().curr)
}

/// 当前节点是否处于 `STATE_SAFE_STOP`（外设下行发送已关闭）
#[inline]
pub fn is_safe_stop() -> bool {
    current_state() == STATE_SAFE_STOP
}

/// 由 MCU 内部或控制面更新节点运行态（仅接受 `STATE_INIT..=STATE_SAFE_STOP`）
pub fn set_node_state(target: u8, reason: u8) -> Option<NodeState> {
    if target > STATE_SAFE_STOP {
        return None;
    }
    let (state, entered_safe_stop) = NODE_STATE.lock(|cell| {
        let mut s = cell.borrow_mut();
        let entered = target == STATE_SAFE_STOP && s.curr != STATE_SAFE_STOP;
        s.prev = s.curr;
        s.curr = target;
        s.reason = reason;
        (*s, entered)
    });
    led::set_node_state(target);
    if entered_safe_stop {
        let next_epoch = SAFE_STOP_WATCH.try_get().unwrap_or(0).wrapping_add(1);
        SAFE_STOP_WATCH.sender().send(next_epoch);
        warn!("CTRL: entered SAFE_STOP (reason={})", reason);
    }
    Some(state)
}

#[derive(Clone, Copy)]
struct WatchdogConfig {
    timeout_ms: u32,
    on_timeout: u8,
    on_link_down: u8,
}

impl WatchdogConfig {
    const fn disabled() -> Self {
        Self {
            timeout_ms: 0,
            on_timeout: WDG_ACTION_SAFE_STOP,
            on_link_down: WDG_LINK_WAIT_TIMEOUT,
        }
    }

    fn from_body(body: &[u8]) -> Option<Self> {
        if body.len() != 8 {
            return None;
        }
        let timeout_ms = u32::from_le_bytes([body[0], body[1], body[2], body[3]]);
        let on_timeout = body[4];
        let on_link_down = body[5];
        if on_timeout > WDG_ACTION_REBOOT || on_link_down > WDG_LINK_IMMEDIATE {
            return None;
        }
        Some(Self {
            timeout_ms,
            on_timeout,
            on_link_down,
        })
    }

    fn write_body(&self, out: &mut [u8]) -> usize {
        out[0..4].copy_from_slice(&self.timeout_ms.to_le_bytes());
        out[4] = self.on_timeout;
        out[5] = self.on_link_down;
        out[6] = 0;
        out[7] = 0;
        8
    }
}

struct WatchdogState {
    cfg: WatchdogConfig,
    last_feed: Instant,
    seen_link_up: bool,
}

impl WatchdogState {
    fn new() -> Self {
        Self {
            cfg: WatchdogConfig::disabled(),
            last_feed: Instant::now(),
            seen_link_up: false,
        }
    }

    #[inline]
    fn feed(&mut self) {
        self.last_feed = Instant::now();
    }

    #[inline]
    fn deadline(&self) -> Instant {
        self.last_feed + Duration::from_millis(u64::from(self.cfg.timeout_ms))
    }

    async fn trigger(&self, reason: u8) {
        match self.cfg.on_timeout {
            WDG_ACTION_REBOOT => {
                led::set_node_state(STATE_REBOOT);
                warn!("CTRL: watchdog triggered REBOOT (reason={})", reason);
                Timer::after_millis(20).await;
                SCB::sys_reset();
            }
            _ => {
                let _ = set_node_state(STATE_SAFE_STOP, reason);
            }
        }
    }
}

async fn handle_node_req(
    resp_buf: &mut [u8; MAX_PAYLOAD_LEN],
    wdg: &mut WatchdogState,
    hdr: CtrlHdr,
    body: &[u8],
) -> Result<usize, u8> {
    let body_out = &mut resp_buf[CTRL_HDR_LEN..];

    match hdr.cmd() {
        CTRL_NODE_DISCOVER_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(encode_node_discover(
                current_state(),
                channel_state,
                |ch_id| {
                    CFG_HANDLERS
                        .lock(|cell| cell.borrow()[usize::from(ch_id)].map_or(0, |s| s.cap_flags))
                },
                body_out,
            ))
        }
        CTRL_NODE_INFO_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(encode_node_info(&uid::uid(), body_out))
        }
        CTRL_NODE_HEARTBEAT_SET => {
            if body.len() != 8 {
                return Err(ERR_BAD_FRAME);
            }
            wdg.feed();
            let uptime_us = Instant::now().as_micros();
            body_out[0..8].copy_from_slice(&uptime_us.to_le_bytes());
            body_out[8..16].copy_from_slice(&body[0..8]);
            Ok(16)
        }
        CTRL_NODE_STATE_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(node_state().write_body(body_out))
        }
        CTRL_NODE_STATE_SET => {
            if body.len() != 4 {
                return Err(ERR_BAD_FRAME);
            }
            let target = body[0];
            if target == STATE_REBOOT {
                if body[1..4] != REBOOT_MAGIC {
                    return Err(ERR_INVALID_ARG);
                }
                led::set_node_state(STATE_REBOOT);
                body_out[0..4].copy_from_slice(&[STATE_REBOOT, current_state(), REASON_HOST_CMD, 0]);
                hdr.reply(resp_buf, Ok(4)).await;
                info!("CTRL: reboot requested by host, resetting...");
                Timer::after_millis(50).await;
                SCB::sys_reset();
            }

            let new_state = set_node_state(target, REASON_HOST_CMD).ok_or(ERR_INVALID_ARG)?;
            if target == STATE_RUN || target == STATE_READY {
                wdg.feed();
            }
            Ok(new_state.write_body(body_out))
        }
        CTRL_NODE_WATCHDOG_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(wdg.cfg.write_body(body_out))
        }
        CTRL_NODE_WATCHDOG_SET => {
            if body.len() != 8 {
                return Err(ERR_BAD_FRAME);
            }
            let next_cfg = WatchdogConfig::from_body(body).ok_or(ERR_INVALID_ARG)?;
            wdg.cfg = next_cfg;
            if wdg.cfg.timeout_ms > 0 {
                wdg.feed();
            }
            info!(
                "CTRL: watchdog updated timeout={}ms on_timeout={} on_link_down={}",
                wdg.cfg.timeout_ms, wdg.cfg.on_timeout, wdg.cfg.on_link_down
            );
            Ok(wdg.cfg.write_body(body_out))
        }
        CTRL_NODE_NET_STATS_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(net::net_stats().write_le_bytes(body_out))
        }
        CTRL_NODE_NET_STATS_SET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            net::reset_net_stats();
            Ok(0)
        }
        _ => Err(ERR_UNSUPPORTED),
    }
}

fn handle_ch_req(hdr: CtrlHdr, body: &[u8], body_out: &mut [u8]) -> Result<usize, u8> {
    if net::channel_desc(hdr.ch_id).is_none() {
        return Err(ERR_UNKNOWN_CH);
    }
    match hdr.cmd() {
        CTRL_CH_STATE_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            let st = CH_STATES.lock(|cell| cell.borrow()[usize::from(hdr.ch_id)]);
            body_out[0..4].copy_from_slice(&[st.curr, st.prev, 0, 0]);
            Ok(4)
        }
        CTRL_CH_STATE_SET => {
            if body.len() != 4 {
                return Err(ERR_BAD_FRAME);
            }
            let (curr, prev) = set_channel_state(hdr.ch_id, body[0]).ok_or(ERR_INVALID_ARG)?;
            body_out[0..4].copy_from_slice(&[curr, prev, 0, 0]);
            Ok(4)
        }
        CTRL_CH_FLUSH_SET => {
            if body.len() != 4 {
                return Err(ERR_BAD_FRAME);
            }
            let dir = body[0];
            if dir == 0 || (dir & !FLUSH_DIR_BOTH) != 0 {
                return Err(ERR_INVALID_ARG);
            }
            let purged = net::flush_channel(
                hdr.ch_id,
                (dir & FLUSH_DIR_RX) != 0,
                (dir & FLUSH_DIR_TX) != 0,
            );
            body_out[0..4].copy_from_slice(&purged.to_le_bytes());
            Ok(4)
        }
        CTRL_CH_STATS_GET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            Ok(net::channel_stats(hdr.ch_id).write_le_bytes(body_out))
        }
        CTRL_CH_STATS_SET => {
            if !body.is_empty() {
                return Err(ERR_BAD_FRAME);
            }
            net::reset_channel_stats(hdr.ch_id);
            Ok(0)
        }
        _ => Err(ERR_UNSUPPORTED),
    }
}

async fn dispatch_packet(
    resp_buf: &mut [u8; MAX_PAYLOAD_LEN],
    wdg: &mut WatchdogState,
    pkt: Packet,
) {
    let Some((hdr, body)) = CtrlHdr::parse(&pkt) else {
        return;
    };
    if !hdr.is_req() {
        return;
    }

    update::notify_host_activity();

    match hdr.group() {
        GROUP_NODE => {
            let res = if hdr.ch_id != CH_SYSTEM {
                Err(ERR_INVALID_ARG)
            } else {
                handle_node_req(resp_buf, wdg, hdr, body).await
            };
            hdr.reply(resp_buf, res).await;
        }
        GROUP_CH => {
            let res = handle_ch_req(hdr, body, &mut resp_buf[CTRL_HDR_LEN..]);
            hdr.reply(resp_buf, res).await;
        }
        GROUP_CFG => {
            let err = if hdr.ch_id == CH_SYSTEM {
                match hdr.cmd() {
                    CTRL_CFG_BLOCK_GET | CTRL_CFG_BLOCK_SET => {
                        OTA_CFG_CH.try_send(pkt).err().map(|_| ERR_BUSY_STATE)
                    }
                    _ => Some(ERR_UNSUPPORTED),
                }
            } else if net::channel_desc(hdr.ch_id).is_none() {
                Some(ERR_UNKNOWN_CH)
            } else {
                match CFG_HANDLERS.lock(|cell| cell.borrow()[usize::from(hdr.ch_id)]) {
                    Some(slot) => slot.tx.try_send(pkt).err().map(|_| ERR_BUSY_STATE),
                    None => Some(ERR_UNSUPPORTED),
                }
            };
            if let Some(code) = err {
                hdr.reply(resp_buf, Err(code)).await;
            }
        }
        _ => {
            hdr.reply(resp_buf, Err(ERR_UNSUPPORTED)).await;
        }
    }
}

/// `0x88B7` 控制面路由与节点管理主任务（含宿主连接看门狗监控）
#[embassy_executor::task]
pub async fn ctrl_task() -> ! {
    let config_rx = net::config_receiver();
    let mut resp_buf = [0u8; MAX_PAYLOAD_LEN];
    let mut wdg = WatchdogState::new();

    loop {
        let link_up = net::is_link_up();
        if link_up {
            wdg.seen_link_up = true;
        }

        let monitor_active = wdg.cfg.timeout_ms > 0 && !is_safe_stop();
        if monitor_active
            && wdg.cfg.on_link_down == WDG_LINK_IMMEDIATE
            && wdg.seen_link_up
            && !link_up
        {
            wdg.trigger(REASON_LINK_DOWN).await;
            continue;
        }

        let wdg_timeout = async {
            if monitor_active {
                Timer::at(wdg.deadline()).await;
            } else {
                core::future::pending::<()>().await;
            }
        };

        let link_drop = async {
            if monitor_active && wdg.cfg.on_link_down == WDG_LINK_IMMEDIATE {
                if !wdg.seen_link_up {
                    net::wait_link_up().await;
                }
                net::wait_link_down().await;
            } else {
                core::future::pending::<()>().await;
            }
        };

        match select3(config_rx.receive(), wdg_timeout, link_drop).await {
            Either3::First(pkt) => {
                dispatch_packet(&mut resp_buf, &mut wdg, pkt).await;
            }
            Either3::Second(()) => {
                wdg.trigger(REASON_WATCHDOG).await;
            }
            Either3::Third(()) => {
                wdg.trigger(REASON_LINK_DOWN).await;
            }
        }
    }
}
