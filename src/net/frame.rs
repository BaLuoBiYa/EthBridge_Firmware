//! 二层透传帧纯编解码与通道发现报文序列化（无状态、无异步或硬件依赖）
//!
//! ## 1. 实时数据帧与配置帧统一物理头（固定 20B，Payload 天然 4 字节对齐）
//! ```text
//! +-------------------+-------------------+-------------------+
//! | Dst MAC (6B)      | Src MAC (6B)      | EtherType (2B BE) |  14B Ethernet II 头 (0x88B5)
//! +-------------------+-------------------+-------------------+
//! | Kind (1B)         | ChId (1B)         | PayloadLen(2B LE) |   6B 固定透传头 (小端序)
//! +-------------------+-------------------+-------------------+
//! | Reserved (2B = 0) | Payload (0..=1494B, 起始偏移 20B, LE) |
//! +-------------------+---------------------------------------+
//! ```
//!
//! ## 2. 上电通道发现协议（`Kind = Config(0x03)`, `ChId = CH_SYSTEM(0xFF)`）
//! - **Linux 请求**：`Payload` 为空或 `[CMD_DISCOVER (0x01)]`。
//! - **MCU 自动响应**：
//!   ```text
//!   [0]    CMD_DISCOVER_RSP (0x81)
//!   [1]    count: u8 (当前板卡已注册的外设通道数量 N)
//!   随后紧跟 N 条记录：
//!     ch_id:    u8         (动态分配的通道号 0..N-1)
//!     kind:     u8         (默认帧分类: 1=Normal, 2=HighPrio)
//!     name_len: u8         (名称长度)
//!     name:     [u8; len]  (UTF-8 字符串，格式 "<外设名>:<类型>"，如 "usart1:rs485")
//!   ```

use defmt::Format;

/// MAC 地址类型
pub type MacAddr = [u8; 6];

/// 二层广播 MAC 地址
pub const BROADCAST_MAC: MacAddr = [0xFF; 6];

/// 默认自定义 EtherType (IEEE 802.1 本地实验段 1)
pub const ETHERTYPE: u16 = 0x88B5;

/// 标准 Ethernet II 头长度
pub const ETH_HDR_LEN: usize = 14;
/// 固定透传头长度 (`kind: 1B` + `ch_id: 1B` + `payload_len: 2B` + `reserved: 2B`)
pub const L2_HDR_LEN: usize = 6;
/// 总帧头长度 (`14 + 6 = 20B`，保证紧随其后的 `Payload` 4 字节对齐)
pub const TOTAL_HDR_LEN: usize = ETH_HDR_LEN + L2_HDR_LEN;
/// 以太网单帧最大字节数 (不含 4B 硬件 FCS)
pub const MAX_ETH_FRAME_LEN: usize = 1514;
/// 单帧最大业务载荷字节数 (`1514 - 20 = 1494`)
pub const MAX_PAYLOAD_LEN: usize = MAX_ETH_FRAME_LEN - TOTAL_HDR_LEN;

/// 系统保留通道号（用于外设通道表发现与板级全局配置）
pub const CH_SYSTEM: u8 = 0xFF;
/// 系统配置命令：查询当前板卡已注册的外设通道映射表
pub const CMD_DISCOVER: u8 = 0x01;
/// 系统配置响应：返回外设通道映射表
pub const CMD_DISCOVER_RSP: u8 = 0x81;

/// 三类透传帧头分类
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Format)]
pub enum FrameKind {
    /// 普通外设透传帧（如 CAN、RS485/UART、I2S）
    Normal = 0x01,
    /// 高优先级实时透传帧（EtherCAT，发送侧优先抢占、接收侧满队列自动覆盖旧帧）
    HighPrio = 0x02,
    /// 外设与系统配置帧（通道发现、波特率修改、使能开关等）
    Config = 0x03,
}

impl FrameKind {
    #[inline]
    pub const fn from_u8(val: u8) -> Option<Self> {
        match val {
            0x01 => Some(Self::Normal),
            0x02 => Some(Self::HighPrio),
            0x03 => Some(Self::Config),
            _ => None,
        }
    }
}

/// 通道描述项（用于构建上电发现表）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Format)]
pub struct ChannelDesc {
    pub ch_id: u8,
    pub kind: FrameKind,
    /// 格式约定 `"<外设名>:<类型>"`，如 `"usart1:rs485"`、`"lan9252:ecat"`
    pub name: &'static str,
}

impl ChannelDesc {
    /// 拆分 `"<name>:<type>"`，例如 `"usart1:rs485"` -> `Some(("usart1", "rs485"))`
    #[inline]
    pub fn name_parts(&self) -> Option<(&'static str, &'static str)> {
        self.name.split_once(':')
    }
}

/// 解析后的二层帧零拷贝视图
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameView<'a> {
    pub dst_mac: MacAddr,
    pub src_mac: MacAddr,
    pub kind: FrameKind,
    pub ch_id: u8,
    pub payload: &'a [u8],
}

/// 判断是否为合法单播 MAC（非全零且组播位为 0）
#[inline]
pub const fn is_unicast_mac(mac: MacAddr) -> bool {
    let non_zero = (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) != 0;
    non_zero && (mac[0] & 0x01) == 0
}

/// 判断是否为通道表发现请求帧
#[inline]
pub fn is_discovery_req(frame: &FrameView<'_>) -> bool {
    frame.kind == FrameKind::Config
        && frame.ch_id == CH_SYSTEM
        && (frame.payload.is_empty() || frame.payload[0] == CMD_DISCOVER)
}

/// 从网卡 DMA 接收缓冲区解码发往本机的透传帧（按 `PayloadLen` 自动剥离硬件最小帧补零）
pub fn decode<'a>(raw: &'a [u8], local_mac: MacAddr) -> Option<FrameView<'a>> {
    if raw.len() < TOTAL_HDR_LEN {
        return None;
    }

    let mut dst_mac = [0u8; 6];
    dst_mac.copy_from_slice(&raw[0..6]);
    let is_for_us = dst_mac == local_mac || dst_mac == BROADCAST_MAC || (dst_mac[0] & 0x01) != 0;
    if !is_for_us {
        return None;
    }

    if u16::from_be_bytes([raw[12], raw[13]]) != ETHERTYPE {
        return None;
    }

    let kind = FrameKind::from_u8(raw[14])?;
    let ch_id = raw[15];
    let payload_len = u16::from_le_bytes([raw[16], raw[17]]) as usize;
    let frame_end = TOTAL_HDR_LEN + payload_len;
    if payload_len > MAX_PAYLOAD_LEN || frame_end > raw.len() {
        return None;
    }

    let mut src_mac = [0u8; 6];
    src_mac.copy_from_slice(&raw[6..12]);

    Some(FrameView {
        dst_mac,
        src_mac,
        kind,
        ch_id,
        payload: &raw[TOTAL_HDR_LEN..frame_end],
    })
}

/// 将透传帧编码写入网卡 DMA 发送缓冲区，返回实际写入的总帧长
#[inline]
pub fn encode(
    buf: &mut [u8],
    dst_mac: MacAddr,
    src_mac: MacAddr,
    kind: FrameKind,
    ch_id: u8,
    payload: &[u8],
) -> Option<usize> {
    let total_len = TOTAL_HDR_LEN + payload.len();
    if payload.len() > MAX_PAYLOAD_LEN || buf.len() < total_len {
        return None;
    }

    buf[0..6].copy_from_slice(&dst_mac);
    buf[6..12].copy_from_slice(&src_mac);
    buf[12..14].copy_from_slice(&ETHERTYPE.to_be_bytes());
    buf[14] = kind as u8;
    buf[15] = ch_id;
    buf[16..18].copy_from_slice(&(payload.len() as u16).to_le_bytes());
    buf[18..20].fill(0);
    buf[TOTAL_HDR_LEN..total_len].copy_from_slice(payload);

    Some(total_len)
}

/// 将已注册的外设通道表序列化为发现响应载荷，返回载荷字节长度
pub fn encode_discovery_rsp(
    out: &mut [u8],
    channels: impl Iterator<Item = ChannelDesc>,
) -> usize {
    if out.len() < 2 {
        return 0;
    }
    out[0] = CMD_DISCOVER_RSP;
    out[1] = 0;

    let mut pos = 2usize;
    let mut count = 0u8;

    for desc in channels {
        let name_bytes = desc.name.as_bytes();
        if name_bytes.is_empty() || name_bytes.len() > u8::MAX as usize {
            continue;
        }
        let needed = 3 + name_bytes.len();
        if pos + needed > out.len() || count == u8::MAX {
            break;
        }

        out[pos] = desc.ch_id;
        out[pos + 1] = desc.kind as u8;
        out[pos + 2] = name_bytes.len() as u8;
        out[pos + 3..pos + needed].copy_from_slice(name_bytes);

        pos += needed;
        count += 1;
    }

    out[1] = count;
    pos
}
