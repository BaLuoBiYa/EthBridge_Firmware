//! CAN / FDCAN 通道配置解析 (`0x88B7 CFG_SETTING / CFG_ACTION`) 与二层以太网透传任务 (`0x88B6`)
//!
//! ## `0x88B6` CAN 数据面帧格式（小端序，4 字节对齐）
//! - `+0..+4`: `id (u32 LE)` — 11-bit 标准 ID 或 29-bit 扩展 ID
//! - `+4`: `flags (u8)` — `Bit0=EXT`, `Bit1=RTR`, `Bit2=FD`, `Bit3=BRS`
//! - `+5`: `len (u8)` — 有效数据字节数（经典 CAN `0..=8`，CAN FD `0..=64`）
//! - `+6..+8`: `reserved (u16 = 0)`
//! - `+8..+8+len`: `data`

#![forbid(unsafe_code)]

use core::fmt::Write;

use defmt::{info, warn};
use embassy_futures::select::{Either4, select4};
use embassy_stm32::{
    can::{
        Can, CanConfigurator, OperatingMode,
        config::{FrameTransmissionConfig, GlobalFilter, NonMatchingFilter},
        filter::{
            Action, EXTENDED_FILTER_MAX, ExtendedFilter, FilterType, STANDARD_FILTER_MAX,
            StandardFilter,
        },
        frame::{FdFrame, Frame, Header},
    },
    pac,
};

use crate::board::{self, Fdcan1Hw, Fdcan2Hw};
use crate::net::{
    self, FrameKind, Packet,
    json::{JsonCursor, JsonWriter, decode_hex, write_hex_bytes},
    proto::*,
};
use crate::task::ctrl::{self, CfgChannel};

const MIN_BITRATE: u32 = 10_000;
const MAX_BITRATE: u32 = 1_000_000;
const MIN_DATA_BITRATE: u32 = 500_000;
const MAX_DATA_BITRATE: u32 = 8_000_000;

const MAX_STD_ID: u32 = 0x7FF;
const MAX_EXT_ID: u32 = 0x1FFF_FFFF;
const MAX_FILTERS: usize = 16;
const MAX_SAFE_STOP_FRAMES: usize = 4;
const CFG_RESP_BUF_LEN: usize = 1280;

const CAN_WIRE_HDR_LEN: usize = 8;
const FLAG_EXT: u8 = 1 << 0;
const FLAG_RTR: u8 = 1 << 1;
const FLAG_FD: u8 = 1 << 2;
const FLAG_BRS: u8 = 1 << 3;

static CFG_CH_FDCAN1: CfgChannel = CfgChannel::new();
static CFG_CH_FDCAN2: CfgChannel = CfgChannel::new();

enum CanHw {
    Fdcan1(Fdcan1Hw),
    Fdcan2(Fdcan2Hw),
}

impl CanHw {
    fn regs(&self) -> pac::can::Fdcan {
        match self {
            Self::Fdcan1(_) => pac::FDCAN1,
            Self::Fdcan2(_) => pac::FDCAN2,
        }
    }

    fn make_configurator(&mut self) -> CanConfigurator<'_> {
        match self {
            Self::Fdcan1(hw) => hw.make_configurator(),
            Self::Fdcan2(hw) => hw.make_configurator(),
        }
    }

    fn start(&mut self, setting: &CanSetting) -> Can<'_> {
        let regs = self.regs();
        let mut cfg_dev = self.make_configurator();

        let mut fd_cfg = cfg_dev.config();
        let nbtr = board::calc_nominal_bit_timing(setting.bitrate).unwrap();
        fd_cfg = fd_cfg.set_nominal_bit_timing(nbtr);

        let mut tdco = None;
        if setting.fd && setting.brs {
            let (dbtr, calc_tdco) =
                board::calc_data_bit_timing(setting.data_bitrate, setting.tdc).unwrap();
            fd_cfg = fd_cfg.set_data_bit_timing(dbtr);
            tdco = calc_tdco;
        }

        fd_cfg.automatic_retransmit = setting.auto_retransmit;
        fd_cfg.frame_transmit = match (setting.fd, setting.brs) {
            (false, _) => FrameTransmissionConfig::ClassicCanOnly,
            (true, false) => FrameTransmissionConfig::AllowFdCan,
            (true, true) => FrameTransmissionConfig::AllowFdCanAndBRS,
        };
        fd_cfg.global_filter = if setting.filter_count == 0 {
            GlobalFilter {
                handle_standard_frames: NonMatchingFilter::IntoRxFifo0,
                handle_extended_frames: NonMatchingFilter::IntoRxFifo0,
                reject_remote_standard_frames: false,
                reject_remote_extended_frames: false,
            }
        } else {
            GlobalFilter {
                handle_standard_frames: NonMatchingFilter::Reject,
                handle_extended_frames: NonMatchingFilter::Reject,
                reject_remote_standard_frames: false,
                reject_remote_extended_frames: false,
            }
        };
        cfg_dev.set_config(fd_cfg);

        // 写入硬件标准/扩展滤波表
        let mut std_filters = [StandardFilter::disable(); STANDARD_FILTER_MAX as usize];
        let mut ext_filters = [ExtendedFilter::disable(); EXTENDED_FILTER_MAX as usize];
        let mut std_idx = 0usize;
        let mut ext_idx = 0usize;

        for rule in &setting.filters[..setting.filter_count] {
            if rule.ext {
                if ext_idx < ext_filters.len() {
                    ext_filters[ext_idx] = ExtendedFilter {
                        filter: FilterType::BitMask {
                            filter: rule.id,
                            mask: rule.mask,
                        },
                        action: Action::StoreInFifo0,
                    };
                    ext_idx += 1;
                }
            } else if std_idx < std_filters.len() {
                std_filters[std_idx] = StandardFilter {
                    filter: FilterType::BitMask {
                        filter: rule.id as u16,
                        mask: rule.mask as u16,
                    },
                    action: Action::StoreInFifo0,
                };
                std_idx += 1;
            }
        }
        cfg_dev.properties().set_standard_filters(&std_filters);
        cfg_dev.properties().set_extended_filters(&ext_filters);

        let mode = if setting.listen_only {
            OperatingMode::BusMonitoringMode
        } else {
            OperatingMode::NormalOperationMode
        };
        let can = cfg_dev.start(mode);
        board::apply_fdcan_tdc(regs, tdco);
        can
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct CanFilterRule {
    ext: bool,
    id: u32,
    mask: u32,
}

impl CanFilterRule {
    const fn empty() -> Self {
        Self {
            ext: false,
            id: 0,
            mask: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct CanSafeStopFrame {
    id: u32,
    ext: bool,
    fd: bool,
    brs: bool,
    len: u8,
    data: [u8; 64],
}

impl CanSafeStopFrame {
    const fn empty() -> Self {
        Self {
            id: 0,
            ext: false,
            fd: false,
            brs: false,
            len: 0,
            data: [0; 64],
        }
    }

    #[inline]
    fn as_bytes(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }
}

#[inline]
const fn is_valid_fd_len(len: usize) -> bool {
    matches!(len, 0..=8 | 12 | 16 | 20 | 24 | 32 | 48 | 64)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct CanSetting {
    bitrate: u32,
    fd: bool,
    brs: bool,
    data_bitrate: u32,
    tdc: bool,
    listen_only: bool,
    auto_retransmit: bool,
    filters: [CanFilterRule; MAX_FILTERS],
    filter_count: usize,
    safe_stop_seq: [CanSafeStopFrame; MAX_SAFE_STOP_FRAMES],
    safe_stop_count: usize,
}

impl Default for CanSetting {
    fn default() -> Self {
        Self {
            bitrate: 1_000_000,
            fd: false,
            brs: false,
            data_bitrate: 5_000_000,
            tdc: true,
            listen_only: false,
            auto_retransmit: true,
            filters: [CanFilterRule::empty(); MAX_FILTERS],
            filter_count: 0,
            safe_stop_seq: [CanSafeStopFrame::empty(); MAX_SAFE_STOP_FRAMES],
            safe_stop_count: 0,
        }
    }
}

impl CanSetting {
    /// 增量解析 UTF-8 JSON 并校验所有字段与硬件分频约束（校验通过后返回新配置）
    fn apply_json(&self, json: &[u8]) -> Result<Self, ()> {
        let mut next = *self;
        let mut cur = JsonCursor::new(json);
        cur.parse_object(|key, c| match key {
            "bitrate" => {
                let v = c.parse_u32()?;
                if !(MIN_BITRATE..=MAX_BITRATE).contains(&v) {
                    return Err(());
                }
                next.bitrate = v;
                Ok(())
            }
            "fd" => {
                next.fd = c.parse_bool()?;
                Ok(())
            }
            "brs" => {
                next.brs = c.parse_bool()?;
                Ok(())
            }
            "data_bitrate" => {
                let v = c.parse_u32()?;
                if !(MIN_DATA_BITRATE..=MAX_DATA_BITRATE).contains(&v) {
                    return Err(());
                }
                next.data_bitrate = v;
                Ok(())
            }
            "tdc" => {
                next.tdc = c.parse_bool()?;
                Ok(())
            }
            "listen_only" => {
                next.listen_only = c.parse_bool()?;
                Ok(())
            }
            "auto_retransmit" => {
                next.auto_retransmit = c.parse_bool()?;
                Ok(())
            }
            "filters" => {
                let mut count = 0usize;
                let mut std_cnt = 0usize;
                let mut ext_cnt = 0usize;
                let mut rules = [CanFilterRule::empty(); MAX_FILTERS];

                c.parse_array(|ec| {
                    if count >= MAX_FILTERS {
                        return Err(());
                    }
                    let mut rule = CanFilterRule::empty();
                    let mut has_id = false;
                    let mut has_mask = false;
                    ec.parse_object(|fk, fc| match fk {
                        "ext" => {
                            rule.ext = fc.parse_bool()?;
                            Ok(())
                        }
                        "id" => {
                            rule.id = fc.parse_u32()?;
                            has_id = true;
                            Ok(())
                        }
                        "mask" => {
                            rule.mask = fc.parse_u32()?;
                            has_mask = true;
                            Ok(())
                        }
                        _ => Err(()),
                    })?;
                    if !has_id || !has_mask {
                        return Err(());
                    }
                    let max_id = if rule.ext { MAX_EXT_ID } else { MAX_STD_ID };
                    if rule.id > max_id || rule.mask > max_id {
                        return Err(());
                    }
                    if rule.ext {
                        ext_cnt += 1;
                        if ext_cnt > EXTENDED_FILTER_MAX as usize {
                            return Err(());
                        }
                    } else {
                        std_cnt += 1;
                        if std_cnt > STANDARD_FILTER_MAX as usize {
                            return Err(());
                        }
                    }
                    rules[count] = rule;
                    count += 1;
                    Ok(())
                })?;

                next.filters = rules;
                next.filter_count = count;
                Ok(())
            }
            "safe_stop_seq" => {
                let mut seq = [CanSafeStopFrame::empty(); MAX_SAFE_STOP_FRAMES];
                let mut count = 0usize;
                c.parse_array(|ec| {
                    if count >= MAX_SAFE_STOP_FRAMES {
                        return Err(());
                    }
                    let mut frame = CanSafeStopFrame::empty();
                    let mut has_id = false;
                    ec.parse_object(|fk, fc| match fk {
                        "id" => {
                            frame.id = fc.parse_u32()?;
                            has_id = true;
                            Ok(())
                        }
                        "ext" => {
                            frame.ext = fc.parse_bool()?;
                            Ok(())
                        }
                        "fd" => {
                            frame.fd = fc.parse_bool()?;
                            Ok(())
                        }
                        "brs" => {
                            frame.brs = fc.parse_bool()?;
                            Ok(())
                        }
                        "data" => {
                            let hex = fc.parse_str()?;
                            let n = decode_hex(hex, &mut frame.data)?;
                            frame.len = n as u8;
                            Ok(())
                        }
                        _ => Err(()),
                    })?;
                    if !has_id {
                        return Err(());
                    }
                    let max_id = if frame.ext { MAX_EXT_ID } else { MAX_STD_ID };
                    if frame.id > max_id {
                        return Err(());
                    }
                    let len = usize::from(frame.len);
                    if frame.fd {
                        if !is_valid_fd_len(len) {
                            return Err(());
                        }
                    } else if len > 8 || frame.brs {
                        return Err(());
                    }
                    seq[count] = frame;
                    count += 1;
                    Ok(())
                })?;
                next.safe_stop_seq = seq;
                next.safe_stop_count = count;
                Ok(())
            }
            _ => Err(()),
        })?;
        cur.finish()?;

        if !next.fd && next.safe_stop_seq[..next.safe_stop_count].iter().any(|f| f.fd) {
            return Err(());
        }

        // 预检时钟分频，避免 `CanHw::start` 在不可达速率上 panic
        board::calc_nominal_bit_timing(next.bitrate).ok_or(())?;
        if next.fd && next.brs {
            board::calc_data_bit_timing(next.data_bitrate, next.tdc).ok_or(())?;
        }
        Ok(next)
    }

    fn write_json(&self, out: &mut [u8]) -> Option<usize> {
        let mut w = JsonWriter::new(out);
        let _ = write!(
            w,
            "{{\"bitrate\":{},\"fd\":{},\"brs\":{},\"data_bitrate\":{},\"tdc\":{},\"listen_only\":{},\"auto_retransmit\":{},\"filters\":[",
            self.bitrate,
            self.fd,
            self.brs,
            self.data_bitrate,
            self.tdc,
            self.listen_only,
            self.auto_retransmit
        );
        for (i, r) in self.filters[..self.filter_count].iter().enumerate() {
            if i > 0 {
                let _ = w.write_str(",");
            }
            let _ = write!(w, "{{\"ext\":{},\"id\":{},\"mask\":{}}}", r.ext, r.id, r.mask);
        }
        let _ = w.write_str("],\"safe_stop_seq\":[");
        for (i, f) in self.safe_stop_seq[..self.safe_stop_count].iter().enumerate() {
            if i > 0 {
                let _ = w.write_str(",");
            }
            let _ = write!(
                w,
                "{{\"id\":{},\"ext\":{},\"fd\":{},\"brs\":{},\"data\":\"",
                f.id, f.ext, f.fd, f.brs
            );
            let _ = write_hex_bytes(&mut w, f.as_bytes());
            let _ = w.write_str("\"}");
        }
        let _ = w.write_str("]}");
        w.finish()
    }
}

fn parse_action_cmd(json: &[u8]) -> Result<&str, ()> {
    let mut cmd: Option<&str> = None;
    let mut cur = JsonCursor::new(json);
    cur.parse_object(|key, c| match key {
        "cmd" => {
            cmd = Some(c.parse_str()?);
            Ok(())
        }
        _ => Err(()),
    })?;
    cur.finish()?;
    cmd.ok_or(())
}

fn encode_can_wire(header: &Header, data: &[u8], out: &mut [u8]) -> Option<usize> {
    let (raw_id, is_ext) = match *header.id() {
        embedded_can::Id::Standard(id) => (u32::from(id.as_raw()), false),
        embedded_can::Id::Extended(id) => (id.as_raw(), true),
    };
    let mut flags = 0u8;
    if is_ext {
        flags |= FLAG_EXT;
    }
    if header.rtr() {
        flags |= FLAG_RTR;
    }
    if header.fdcan() {
        flags |= FLAG_FD;
    }
    if header.bit_rate_switching() {
        flags |= FLAG_BRS;
    }

    if header.rtr() {
        let rtr_len = header.len().min(8);
        let total = CAN_WIRE_HDR_LEN + usize::from(rtr_len);
        if total > out.len() {
            return None;
        }
        out[0..4].copy_from_slice(&raw_id.to_le_bytes());
        out[4] = flags;
        out[5] = rtr_len;
        out[6..total].fill(0);
        return Some(total);
    }

    let total = CAN_WIRE_HDR_LEN + data.len();
    if total > out.len() || data.len() > 64 {
        return None;
    }
    out[0..4].copy_from_slice(&raw_id.to_le_bytes());
    out[4] = flags;
    out[5] = data.len() as u8;
    out[6..8].fill(0);
    out[8..total].copy_from_slice(data);
    Some(total)
}

async fn send_wire_to_can(can: &mut Can<'_>, setting: &CanSetting, raw: &[u8]) -> Result<(), ()> {
    if raw.len() < CAN_WIRE_HDR_LEN {
        return Err(());
    }
    let raw_id = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
    let flags = raw[4];
    let len = usize::from(raw[5]);
    let rtr = (flags & FLAG_RTR) != 0;

    let id = if (flags & FLAG_EXT) != 0 {
        embedded_can::Id::Extended(embedded_can::ExtendedId::new(raw_id).ok_or(())?)
    } else {
        embedded_can::Id::Standard(
            embedded_can::StandardId::new(u16::try_from(raw_id).map_err(|_| ())?).ok_or(())?,
        )
    };
    let want_fd = (flags & FLAG_FD) != 0 || (!rtr && len > 8);
    let want_brs = (flags & FLAG_BRS) != 0 && setting.brs;

    if rtr {
        if want_fd || len > 8 {
            return Err(());
        }
        let frame = Frame::new_remote(id, len).map_err(|_| ())?;
        can.write(&frame).await;
        return Ok(());
    }

    if raw.len() < CAN_WIRE_HDR_LEN + len {
        return Err(());
    }
    let data = &raw[CAN_WIRE_HDR_LEN..CAN_WIRE_HDR_LEN + len];

    if want_fd {
        if !setting.fd {
            return Err(());
        }
        let hdr = Header::new_fd(id, len as u8, false, want_brs);
        let frame = FdFrame::new(hdr, data).map_err(|_| ())?;
        can.write_fd(&frame).await;
    } else {
        let hdr = Header::new(id, len as u8, false);
        let frame = Frame::new(hdr, data).map_err(|_| ())?;
        can.write(&frame).await;
    }
    Ok(())
}

/// 处理发往本 CAN 通道的 `CFG_*` 帧，返回是否需要重建 FDCAN 外设实例
async fn handle_cfg_pkt(
    name: &'static str,
    ch_id: u8,
    setting: &mut CanSetting,
    resp_buf: &mut [u8],
    pkt: Packet,
) -> bool {
    let payload = pkt.payload();
    if payload.len() < CTRL_HDR_LEN {
        return false;
    }
    let ctrl_word = u16::from_le_bytes([payload[0], payload[1]]);
    let seq = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
    let src_mac = pkt.src_mac();
    let body = &payload[CTRL_HDR_LEN..];

    match ctrl_word & !FLAG_NO_ACK {
        CTRL_CFG_SETTING_GET => {
            if !body.is_empty() {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return false;
            }
            let Some(n) = setting.write_json(&mut resp_buf[CTRL_HDR_LEN..]) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_HW_IO, 0).await;
                return false;
            };
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, n).await;
            false
        }
        CTRL_CFG_SETTING_SET => {
            let Ok(next) = setting.apply_json(body) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                return false;
            };
            *setting = next;
            info!(
                "CAN [{}] cfg updated: bitrate={} fd={} brs={} data={} filters={}",
                name,
                setting.bitrate,
                setting.fd,
                setting.brs,
                setting.data_bitrate,
                setting.filter_count
            );
            let Some(n) = setting.write_json(&mut resp_buf[CTRL_HDR_LEN..]) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_HW_IO, 0).await;
                return true;
            };
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, n).await;
            true
        }
        CTRL_CFG_ACTION_SET => match parse_action_cmd(body) {
            Ok("bus_recover") => {
                info!("CAN [{}] bus_recover requested", name);
                let ok_json = b"{\"ok\":true}";
                resp_buf[CTRL_HDR_LEN..CTRL_HDR_LEN + ok_json.len()].copy_from_slice(ok_json);
                send_reply(
                    resp_buf,
                    src_mac,
                    ch_id,
                    ctrl_word,
                    seq,
                    STATUS_OK,
                    ok_json.len(),
                )
                .await;
                true
            }
            Ok(_) => {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
                false
            }
            Err(()) => {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                false
            }
        },
        _ => {
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
            false
        }
    }
}

async fn read_can_wire(can: &mut Can<'_>, fd_mode: bool, out: &mut [u8]) -> Result<usize, ()> {
    if fd_mode {
        match can.read_fd().await {
            Ok(env) => encode_can_wire(env.frame.header(), env.frame.data(), out).ok_or(()),
            Err(_) => Err(()),
        }
    } else {
        match can.read().await {
            Ok(env) => encode_can_wire(env.frame.header(), env.frame.data(), out).ok_or(()),
            Err(_) => Err(()),
        }
    }
}

async fn send_safe_stop_seq(name: &'static str, can: &mut Can<'_>, setting: &CanSetting) {
    if setting.safe_stop_count == 0 || setting.listen_only {
        return;
    }
    info!(
        "CAN [{}] sending safe_stop_seq ({} frames)",
        name, setting.safe_stop_count
    );
    for f in &setting.safe_stop_seq[..setting.safe_stop_count] {
        let id = if f.ext {
            let Some(ext) = embedded_can::ExtendedId::new(f.id) else {
                continue;
            };
            embedded_can::Id::Extended(ext)
        } else {
            let Some(std) = embedded_can::StandardId::new(f.id as u16) else {
                continue;
            };
            embedded_can::Id::Standard(std)
        };
        if f.fd {
            let hdr = Header::new_fd(id, f.len, false, f.brs && setting.brs);
            if let Ok(frame) = FdFrame::new(hdr, f.as_bytes()) {
                can.write_fd(&frame).await;
            }
        } else {
            let hdr = Header::new(id, f.len, false);
            if let Ok(frame) = Frame::new(hdr, f.as_bytes()) {
                can.write(&frame).await;
            }
        }
    }
}

#[embassy_executor::task(pool_size = 2)]
async fn can_port_task(
    name: &'static str,
    mut hw: CanHw,
    cfg_ch: &'static CfgChannel,
) -> ! {
    let port = net::register(FrameKind::Normal, name);
    ctrl::register_cfg(port.id(), CAP_CFG_SETTING | CAP_CFG_ACTION, cfg_ch.sender());
    let cfg_rx = cfg_ch.receiver();
    let mut safe_stop_rx = ctrl::subscribe_safe_stop();

    let mut setting = CanSetting::default();
    let mut resp_buf = [0u8; CFG_RESP_BUF_LEN];
    let mut wire_buf = [0u8; CAN_WIRE_HDR_LEN + 64];

    info!("CAN [{}] ready (ch_id={})", name, port.id());

    loop {
        let mut can = hw.start(&setting);

        loop {
            match select4(
                safe_stop_rx.changed(),
                cfg_rx.receive(),
                port.recv(),
                read_can_wire(&mut can, setting.fd, &mut wire_buf),
            )
            .await
            {
                Either4::First(_) => {
                    if ctrl::channel_state(port.id()) != CH_STATE_DISABLED {
                        send_safe_stop_seq(name, &mut can, &setting).await;
                    }
                }
                Either4::Second(cfg_pkt) => {
                    if handle_cfg_pkt(name, port.id(), &mut setting, &mut resp_buf, cfg_pkt).await {
                        // 退出内层循环以释放 `can`，在外层按新配置重新初始化 FDCAN
                        break;
                    }
                }
                Either4::Third(data_pkt) => {
                    if ctrl::is_safe_stop() {
                        continue;
                    }
                    let raw = data_pkt.payload();
                    match ctrl::channel_state(port.id()) {
                        CH_STATE_DISABLED => {}
                        CH_STATE_LOOPBACK => {
                            let _ = port.try_send(raw);
                        }
                        _ => {
                            if !setting.listen_only
                                && send_wire_to_can(&mut can, &setting, raw).await.is_err()
                            {
                                warn!("CAN [{}] invalid tx wire frame (len={})", name, raw.len());
                            }
                        }
                    }
                }
                Either4::Fourth(rx_res) => match rx_res {
                    Ok(n) => {
                        if ctrl::channel_state(port.id()) == CH_STATE_ENABLED {
                            let _ = port.try_send(&wire_buf[..n]);
                        }
                    }
                    Err(()) => {
                        warn!("CAN [{}] rx bus error", name);
                    }
                },
            }
        }
    }
}

/// 启动板载 2 路 FDCAN 通道任务 (`fdcan1 / fdcan2`)
pub fn spawn_all(spawner: embassy_executor::Spawner, fdcan1: Fdcan1Hw, fdcan2: Fdcan2Hw) {
    spawner
        .spawn(can_port_task("fdcan1:can", CanHw::Fdcan1(fdcan1), &CFG_CH_FDCAN1).unwrap());
    spawner
        .spawn(can_port_task("fdcan2:can", CanHw::Fdcan2(fdcan2), &CFG_CH_FDCAN2).unwrap());
}
