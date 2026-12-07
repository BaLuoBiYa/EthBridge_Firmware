//! `0x88B7` 控制面路由与节点管理任务（协议常量与编解码位于 `net::proto`）

#![allow(dead_code)]

use core::cell::RefCell;

use cortex_m::peripheral::SCB;
use defmt::info;
use embassy_stm32::uid;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_sync::channel::{Channel, Receiver, Sender};
use embassy_time::{Instant, Timer};

use crate::net::{self, CH_SYSTEM, MAX_CHANNELS, MAX_PAYLOAD_LEN, MacAddr, Packet, proto::*};
use crate::task::update;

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

/// 获取当前节点运行态快照（可在任意任务中调用）
pub fn node_state() -> NodeState {
    NODE_STATE.lock(|cell| *cell.borrow())
}

/// 获取当前节点运行态编码值（`STATE_*`）
pub fn current_state() -> u8 {
    NODE_STATE.lock(|cell| cell.borrow().curr)
}

/// 由 MCU 内部或控制面更新节点运行态（仅接受 `STATE_INIT..=STATE_SAFE_STOP`）
pub fn set_node_state(target: u8, reason: u8) -> Option<NodeState> {
    if target > STATE_SAFE_STOP {
        return None;
    }
    Some(NODE_STATE.lock(|cell| {
        let mut s = cell.borrow_mut();
        s.prev = s.curr;
        s.curr = target;
        s.reason = reason;
        *s
    }))
}

async fn handle_node_req(
    resp_buf: &mut [u8; MAX_PAYLOAD_LEN],
    dst_mac: MacAddr,
    ctrl_word: u16,
    seq: u32,
    body: &[u8],
) {
    let body_out = &mut resp_buf[CTRL_HDR_LEN..];

    match ctrl_word & !FLAG_NO_ACK {
        CTRL_NODE_DISCOVER_GET => {
            if !body.is_empty() {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let n = encode_node_discover(
                current_state(),
                channel_state,
                |ch_id| {
                    CFG_HANDLERS
                        .lock(|cell| cell.borrow()[usize::from(ch_id)].map_or(0, |s| s.cap_flags))
                },
                body_out,
            );
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, n).await;
        }
        CTRL_NODE_INFO_GET => {
            if !body.is_empty() {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let n = encode_node_info(&uid::uid(), body_out);
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, n).await;
        }
        CTRL_NODE_HEARTBEAT_SET => {
            if body.len() != 8 {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let uptime_us = Instant::now().as_micros();
            body_out[0..8].copy_from_slice(&uptime_us.to_le_bytes());
            body_out[8..16].copy_from_slice(&body[0..8]);
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, 16).await;
        }
        CTRL_NODE_STATE_GET => {
            if !body.is_empty() {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let n = node_state().write_body(body_out);
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, n).await;
        }
        CTRL_NODE_STATE_SET => {
            if body.len() != 4 {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let target = body[0];
            if target == STATE_REBOOT {
                if body[1..4] != REBOOT_MAGIC {
                    send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_INVALID_ARG, 0)
                        .await;
                    return;
                }
                body_out[0..4].copy_from_slice(&[STATE_REBOOT, current_state(), REASON_HOST_CMD, 0]);
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, 4).await;
                info!("CTRL: reboot requested by host, resetting...");
                Timer::after_millis(50).await;
                SCB::sys_reset();
            }

            let Some(new_state) = set_node_state(target, REASON_HOST_CMD) else {
                send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                return;
            };
            let n = new_state.write_body(body_out);
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, STATUS_OK, n).await;
        }
        _ => {
            send_reply(resp_buf, dst_mac, CH_SYSTEM, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
        }
    }
}

async fn dispatch_packet(resp_buf: &mut [u8; MAX_PAYLOAD_LEN], pkt: Packet) {
    let payload = pkt.payload();
    if payload.len() < CTRL_HDR_LEN {
        return;
    }

    let ctrl_word = u16::from_le_bytes([payload[0], payload[1]]);
    if (ctrl_word & ROLE_MASK) != ROLE_REQ {
        return;
    }

    let seq = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
    let ch_id = pkt.ch_id();
    let src_mac = pkt.src_mac();
    let group = ((ctrl_word >> 8) & 0x0F) as u8;

    update::notify_host_activity();

    match group {
        GROUP_NODE => {
            if ch_id != CH_SYSTEM {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                return;
            }
            handle_node_req(resp_buf, src_mac, ctrl_word, seq, &payload[CTRL_HDR_LEN..]).await;
        }
        GROUP_CH => {
            if net::channel_desc(ch_id).is_none() {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNKNOWN_CH, 0).await;
                return;
            }
            let body = &payload[CTRL_HDR_LEN..];
            let body_out = &mut resp_buf[CTRL_HDR_LEN..];
            match ctrl_word & !FLAG_NO_ACK {
                CTRL_CH_STATE_GET => {
                    if !body.is_empty() {
                        send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BAD_FRAME, 0)
                            .await;
                        return;
                    }
                    let st = CH_STATES.lock(|cell| cell.borrow()[usize::from(ch_id)]);
                    body_out[0..4].copy_from_slice(&[st.curr, st.prev, 0, 0]);
                    send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, 4).await;
                }
                CTRL_CH_STATE_SET => {
                    if body.len() != 4 {
                        send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BAD_FRAME, 0)
                            .await;
                        return;
                    }
                    let Some((curr, prev)) = set_channel_state(ch_id, body[0]) else {
                        send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0)
                            .await;
                        return;
                    };
                    body_out[0..4].copy_from_slice(&[curr, prev, 0, 0]);
                    send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, 4).await;
                }
                _ => {
                    send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
                }
            }
        }
        GROUP_CFG => {
            if ch_id == CH_SYSTEM {
                match ctrl_word & !FLAG_NO_ACK {
                    CTRL_CFG_BLOCK_GET | CTRL_CFG_BLOCK_SET => {
                        if OTA_CFG_CH.try_send(pkt).is_err() {
                            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BUSY_STATE, 0)
                                .await;
                        }
                    }
                    _ => {
                        send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0)
                            .await;
                    }
                }
                return;
            }

            if net::channel_desc(ch_id).is_none() {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNKNOWN_CH, 0).await;
                return;
            }

            let handler = CFG_HANDLERS.lock(|cell| cell.borrow()[usize::from(ch_id)]);
            match handler {
                Some(slot) => {
                    if slot.tx.try_send(pkt).is_err() {
                        send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BUSY_STATE, 0)
                            .await;
                    }
                }
                None => {
                    send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
                }
            }
        }
        _ => {
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
        }
    }
}

/// `0x88B7` 控制面路由与节点管理主任务
#[embassy_executor::task]
pub async fn ctrl_task() -> ! {
    let config_rx = net::config_receiver();
    let mut resp_buf = [0u8; MAX_PAYLOAD_LEN];

    loop {
        let pkt = config_rx.receive().await;
        dispatch_packet(&mut resp_buf, pkt).await;
    }
}
