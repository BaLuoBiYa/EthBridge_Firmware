//! `0x88B7` 控制面协议常量、应答封装与 `NODE_*` 载荷编解码（无状态、可复用于各业务任务）

use super::{FrameKind, MAX_CHANNELS, MAX_PAYLOAD_LEN, MacAddr, Packet, channel_desc, send_raw};

pub const CTRL_HDR_LEN: usize = 8;

pub const ROLE_MASK: u16 = 0xC000;
pub const ROLE_REQ: u16 = 0x0000;
pub const ROLE_ACK: u16 = 0x8000;
pub const ROLE_NACK: u16 = 0xC000;
pub const FLAG_NO_ACK: u16 = 0x2000;
pub const FLAG_WRITE: u16 = 0x1000;

pub const GROUP_NODE: u8 = 0x0;
pub const GROUP_CH: u8 = 0x1;
pub const GROUP_CFG: u8 = 0x2;

pub const CTRL_NODE_DISCOVER_GET: u16 = 0x0001;
pub const CTRL_NODE_INFO_GET: u16 = 0x0002;
pub const CTRL_NODE_HEARTBEAT_SET: u16 = 0x1003;
pub const CTRL_NODE_STATE_GET: u16 = 0x0004;
pub const CTRL_NODE_STATE_SET: u16 = 0x1004;
pub const CTRL_NODE_WATCHDOG_GET: u16 = 0x0005;
pub const CTRL_NODE_WATCHDOG_SET: u16 = 0x1005;
pub const CTRL_NODE_NET_STATS_GET: u16 = 0x0006;
pub const CTRL_NODE_NET_STATS_SET: u16 = 0x1006;
pub const CTRL_CH_STATE_GET: u16 = 0x0101;
pub const CTRL_CH_STATE_SET: u16 = 0x1101;
pub const CTRL_CH_FLUSH_SET: u16 = 0x1102;
pub const CTRL_CH_STATS_GET: u16 = 0x0103;
pub const CTRL_CH_STATS_SET: u16 = 0x1103;
pub const CTRL_CFG_SETTING_GET: u16 = 0x0201;
pub const CTRL_CFG_SETTING_SET: u16 = 0x1201;
pub const CTRL_CFG_ACTION_SET: u16 = 0x1202;
pub const CTRL_CFG_BLOCK_GET: u16 = 0x0203;
pub const CTRL_CFG_BLOCK_SET: u16 = 0x1203;

pub const STATUS_OK: u8 = 0x00;
pub const ERR_BAD_FRAME: u8 = 0x01;
pub const ERR_UNKNOWN_CH: u8 = 0x02;
pub const ERR_UNSUPPORTED: u8 = 0x03;
pub const ERR_INVALID_ARG: u8 = 0x04;
pub const ERR_BUSY_STATE: u8 = 0x05;
pub const ERR_HW_IO: u8 = 0x06;
pub const ERR_VERIFY_FAIL: u8 = 0x08;

pub const CAP_CFG_SETTING: u16 = 1 << 0;
pub const CAP_CFG_ACTION: u16 = 1 << 1;

pub const STATE_INIT: u8 = 0;
pub const STATE_READY: u8 = 1;
pub const STATE_RUN: u8 = 2;
pub const STATE_SAFE_STOP: u8 = 3;
pub const STATE_REBOOT: u8 = 0xFF;
pub const REBOOT_MAGIC: [u8; 3] = *b"RST";

pub const REASON_BOOT: u8 = 0;
pub const REASON_HOST_CMD: u8 = 1;
pub const REASON_WATCHDOG: u8 = 2;
pub const REASON_LINK_DOWN: u8 = 3;

pub const WDG_ACTION_SAFE_STOP: u8 = 0;
pub const WDG_ACTION_REBOOT: u8 = 1;
pub const WDG_LINK_WAIT_TIMEOUT: u8 = 0;
pub const WDG_LINK_IMMEDIATE: u8 = 1;

pub const CH_STATE_DISABLED: u8 = 0;
pub const CH_STATE_ENABLED: u8 = 1;
pub const CH_STATE_LOOPBACK: u8 = 2;

pub const FLUSH_DIR_RX: u8 = 0x01;
pub const FLUSH_DIR_TX: u8 = 0x02;
pub const FLUSH_DIR_BOTH: u8 = 0x03;

const PROTO_MAJOR: u8 = 1;
const PROTO_MINOR: u8 = 0;
const BOARD_NAME: &[u8] = b"EthBridge-STM32H563";

include!(concat!(env!("OUT_DIR"), "/version.rs"));

/// 解析后的 `0x88B7` 控制面请求头（`Copy`，不借用 `Packet`）
#[derive(Clone, Copy)]
pub struct CtrlHdr {
    pub src_mac: MacAddr,
    pub ch_id: u8,
    pub ctrl_word: u16,
    pub seq: u32,
}

impl CtrlHdr {
    pub fn parse(pkt: &Packet) -> Option<(Self, &[u8])> {
        let payload = pkt.payload();
        if payload.len() < CTRL_HDR_LEN {
            return None;
        }
        let hdr = Self {
            src_mac: pkt.src_mac(),
            ch_id: pkt.ch_id(),
            ctrl_word: u16::from_le_bytes([payload[0], payload[1]]),
            seq: u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]),
        };
        Some((hdr, &payload[CTRL_HDR_LEN..]))
    }

    #[inline]
    pub const fn cmd(self) -> u16 {
        self.ctrl_word & !FLAG_NO_ACK
    }

    #[inline]
    pub const fn group(self) -> u8 {
        ((self.ctrl_word >> 8) & 0x0F) as u8
    }

    #[inline]
    pub const fn is_req(self) -> bool {
        (self.ctrl_word & ROLE_MASK) == ROLE_REQ
    }

    pub async fn reply(self, resp_buf: &mut [u8], res: Result<usize, u8>) {
        let (status, body_len) = match res {
            Ok(n) => (STATUS_OK, n),
            Err(code) => (code, 0),
        };
        send_reply(
            resp_buf,
            self.src_mac,
            self.ch_id,
            self.ctrl_word,
            self.seq,
            status,
            body_len,
        )
        .await;
    }
}

/// 填充 8B 控制子头并按请求源 MAC 原路单播回发（`NoAck` 请求自动静默跳过）
pub async fn send_reply(
    resp_buf: &mut [u8],
    dst_mac: MacAddr,
    ch_id: u8,
    req_ctrl: u16,
    seq: u32,
    status: u8,
    body_len: usize,
) {
    if (req_ctrl & FLAG_NO_ACK) != 0 {
        return;
    }
    let total = CTRL_HDR_LEN + body_len;
    if total > resp_buf.len().min(MAX_PAYLOAD_LEN) {
        return;
    }
    let rsp_ctrl = if status == STATUS_OK {
        req_ctrl | ROLE_ACK
    } else {
        req_ctrl | ROLE_NACK
    };
    resp_buf[0..2].copy_from_slice(&rsp_ctrl.to_le_bytes());
    resp_buf[2] = status;
    resp_buf[3] = 0;
    resp_buf[4..8].copy_from_slice(&seq.to_le_bytes());

    let _ = send_raw(dst_mac, FrameKind::Config, ch_id, &resp_buf[..total]).await;
}

/// 编码 `NODE_DISCOVER (0x8001)` 应答 `Body`，返回写入字节数
pub fn encode_node_discover(
    node_state: u8,
    mut ch_state_of: impl FnMut(u8) -> u8,
    mut cap_flags_of: impl FnMut(u8) -> u16,
    out: &mut [u8],
) -> usize {
    out[0] = 0;
    out[1] = node_state;
    out[2..4].fill(0);

    let mut pos = 4usize;
    let mut count = 0u8;

    for id in 0..MAX_CHANNELS {
        let ch_id = id as u8;
        let Some(desc) = channel_desc(ch_id) else {
            continue;
        };
        let name = desc.name.as_bytes();
        if name.is_empty() || name.len() > u8::MAX as usize {
            continue;
        }
        let needed = 7 + name.len();
        if pos + needed > out.len() {
            break;
        }

        out[pos] = desc.ch_id;
        out[pos + 1] = ch_state_of(ch_id);
        out[pos + 2..pos + 4].copy_from_slice(&desc.kind.ethertype().to_le_bytes());
        out[pos + 4..pos + 6].copy_from_slice(&cap_flags_of(ch_id).to_le_bytes());
        out[pos + 6] = name.len() as u8;
        out[pos + 7..pos + needed].copy_from_slice(name);

        pos += needed;
        count += 1;
    }

    out[0] = count;
    pos
}

/// 编码 `NODE_INFO (0x8002)` 应答 `Body`，返回写入字节数
pub fn encode_node_info(chip_uid: &[u8], out: &mut [u8]) -> usize {
    let name_len = BOARD_NAME.len();

    out[0] = PROTO_MAJOR;
    out[1] = PROTO_MINOR;
    out[2] = FW_MAJOR;
    out[3] = FW_MINOR;
    out[4..6].copy_from_slice(&FW_PATCH.to_le_bytes());
    out[6] = MAX_CHANNELS as u8;
    out[7] = name_len as u8;
    out[8..20].fill(0);
    let uid_copy = chip_uid.len().min(12);
    out[8..8 + uid_copy].copy_from_slice(&chip_uid[..uid_copy]);
    out[20..24].copy_from_slice(&GIT_HASH.to_le_bytes());
    out[24..24 + name_len].copy_from_slice(BOARD_NAME);

    24 + name_len
}
