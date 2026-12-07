//! RS-485 通道配置解析 (`0x88B7 CFG_SETTING`) 与二层以太网透传任务 (`0x88B6`)

#![forbid(unsafe_code)]

use core::fmt::Write;

use defmt::{info, warn};
use embassy_futures::select::{Either4, select4};
use embassy_stm32::{
    mode::Async,
    usart::{self, DataBits, Parity, StopBits, Uart},
};
use embassy_time::{Duration, Timer, with_timeout};

use crate::net::{
    self, FrameKind, MAX_PAYLOAD_LEN, Packet,
    json::{JsonCursor, JsonWriter, decode_hex, write_hex_bytes},
    proto::*,
};
use crate::task::ctrl::{self, CfgChannel};

const MIN_BAUD_RATE: u32 = 1_200;
const MAX_BAUD_RATE: u32 = 20_000_000;
const MAX_IDLE_TIMEOUT_US: u32 = 1_000_000;
const MAX_TURNAROUND_US: u32 = 100_000;
const MAX_SAFE_STOP_FRAMES: usize = 4;
const MAX_SAFE_STOP_FRAME_LEN: usize = 32;
const CFG_RESP_BUF_LEN: usize = 512;

static CFG_CH_USART1: CfgChannel = CfgChannel::new();
static CFG_CH_USART6: CfgChannel = CfgChannel::new();
static CFG_CH_UART4: CfgChannel = CfgChannel::new();
static CFG_CH_UART5: CfgChannel = CfgChannel::new();

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ParityKind {
    None,
    Even,
    Odd,
}

impl ParityKind {
    const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Even => "even",
            Self::Odd => "odd",
        }
    }

    fn from_str(s: &str) -> Option<Self> {
        match s {
            "none" => Some(Self::None),
            "even" => Some(Self::Even),
            "odd" => Some(Self::Odd),
            _ => None,
        }
    }

    const fn to_hal(self) -> Parity {
        match self {
            Self::None => Parity::ParityNone,
            Self::Even => Parity::ParityEven,
            Self::Odd => Parity::ParityOdd,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct SafeStopFrame {
    len: u8,
    data: [u8; MAX_SAFE_STOP_FRAME_LEN],
}

impl SafeStopFrame {
    const fn empty() -> Self {
        Self {
            len: 0,
            data: [0; MAX_SAFE_STOP_FRAME_LEN],
        }
    }

    #[inline]
    fn as_bytes(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Rs485Setting {
    baud_rate: u32,
    data_bits: u8,
    parity: ParityKind,
    stop_bits: u8,
    idle_timeout_us: u32,
    turnaround_us: u32,
    max_frame_len: u16,
    safe_stop_seq: [SafeStopFrame; MAX_SAFE_STOP_FRAMES],
    safe_stop_count: usize,
}

impl Default for Rs485Setting {
    fn default() -> Self {
        Self {
            baud_rate: 115_200,
            data_bits: 8,
            parity: ParityKind::None,
            stop_bits: 1,
            idle_timeout_us: 20_000,
            turnaround_us: 200,
            max_frame_len: 1024,
            safe_stop_seq: [SafeStopFrame::empty(); MAX_SAFE_STOP_FRAMES],
            safe_stop_count: 0,
        }
    }
}

impl Rs485Setting {
    /// 增量解析 UTF-8 JSON 并校验所有字段合法性（仅在整包校验通过后返回新配置）
    fn apply_json(&self, json: &[u8]) -> Result<Self, ()> {
        let mut next = *self;
        let mut cur = JsonCursor::new(json);
        cur.parse_object(|key, c| match key {
            "baud_rate" => {
                let v = c.parse_u32()?;
                if !(MIN_BAUD_RATE..=MAX_BAUD_RATE).contains(&v) {
                    return Err(());
                }
                next.baud_rate = v;
                Ok(())
            }
            "data_bits" => {
                let v = c.parse_u8()?;
                if v != 7 && v != 8 {
                    return Err(());
                }
                next.data_bits = v;
                Ok(())
            }
            "parity" => {
                let s = c.parse_str()?;
                next.parity = ParityKind::from_str(s).ok_or(())?;
                Ok(())
            }
            "stop_bits" => {
                let v = c.parse_u8()?;
                if v != 1 && v != 2 {
                    return Err(());
                }
                next.stop_bits = v;
                Ok(())
            }
            "idle_timeout_us" => {
                let v = c.parse_u32()?;
                if v > MAX_IDLE_TIMEOUT_US {
                    return Err(());
                }
                next.idle_timeout_us = v;
                Ok(())
            }
            "turnaround_us" => {
                let v = c.parse_u32()?;
                if v > MAX_TURNAROUND_US {
                    return Err(());
                }
                next.turnaround_us = v;
                Ok(())
            }
            "max_frame_len" => {
                let v = c.parse_u16()?;
                if v == 0 || usize::from(v) > MAX_PAYLOAD_LEN {
                    return Err(());
                }
                next.max_frame_len = v;
                Ok(())
            }
            "safe_stop_seq" => {
                let mut seq = [SafeStopFrame::empty(); MAX_SAFE_STOP_FRAMES];
                let mut count = 0usize;
                c.parse_array(|elem| {
                    if count >= MAX_SAFE_STOP_FRAMES {
                        return Err(());
                    }
                    let hex = elem.parse_str()?;
                    let mut frame = SafeStopFrame::empty();
                    let n = decode_hex(hex, &mut frame.data)?;
                    if n == 0 {
                        return Err(());
                    }
                    frame.len = n as u8;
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
        Ok(next)
    }

    fn write_json(&self, out: &mut [u8]) -> Option<usize> {
        let mut w = JsonWriter::new(out);
        let _ = write!(
            w,
            "{{\"baud_rate\":{},\"data_bits\":{},\"parity\":\"{}\",\"stop_bits\":{},\"idle_timeout_us\":{},\"turnaround_us\":{},\"max_frame_len\":{},\"safe_stop_seq\":[",
            self.baud_rate,
            self.data_bits,
            self.parity.as_str(),
            self.stop_bits,
            self.idle_timeout_us,
            self.turnaround_us,
            self.max_frame_len
        );
        for (i, frame) in self.safe_stop_seq[..self.safe_stop_count].iter().enumerate() {
            if i > 0 {
                let _ = write!(w, ",");
            }
            let _ = write!(w, "\"");
            let _ = write_hex_bytes(&mut w, frame.as_bytes());
            let _ = write!(w, "\"");
        }
        let _ = write!(w, "]}}");
        w.finish()
    }

    fn to_usart_config(&self) -> usart::Config {
        let mut cfg = usart::Config::default();
        cfg.baudrate = self.baud_rate;
        cfg.data_bits = match self.data_bits {
            7 => DataBits::DataBits7,
            _ => DataBits::DataBits8,
        };
        cfg.parity = self.parity.to_hal();
        cfg.stop_bits = match self.stop_bits {
            2 => StopBits::STOP2,
            _ => StopBits::STOP1,
        };
        cfg
    }
}

fn apply_uart_config(
    uart: &mut Uart<'static, Async>,
    cfg: &usart::Config,
) -> Result<(), usart::ConfigError> {
    let (tx, rx) = uart.split_ref();
    tx.set_config(cfg)?;
    rx.set_config(cfg)
}

async fn handle_cfg_pkt(
    name: &'static str,
    ch_id: u8,
    uart: &mut Uart<'static, Async>,
    setting: &mut Rs485Setting,
    resp_buf: &mut [u8],
    pkt: Packet,
) {
    let payload = pkt.payload();
    if payload.len() < CTRL_HDR_LEN {
        return;
    }
    let ctrl_word = u16::from_le_bytes([payload[0], payload[1]]);
    let seq = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
    let src_mac = pkt.src_mac();
    let body = &payload[CTRL_HDR_LEN..];

    match ctrl_word & !FLAG_NO_ACK {
        CTRL_CFG_SETTING_GET => {
            if !body.is_empty() {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_BAD_FRAME, 0).await;
                return;
            }
            let Some(n) = setting.write_json(&mut resp_buf[CTRL_HDR_LEN..]) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_HW_IO, 0).await;
                return;
            };
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, n).await;
        }
        CTRL_CFG_SETTING_SET => {
            let Ok(next) = setting.apply_json(body) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                return;
            };
            let hal_cfg = next.to_usart_config();
            if apply_uart_config(uart, &hal_cfg).is_err() {
                let _ = apply_uart_config(uart, &setting.to_usart_config());
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_INVALID_ARG, 0).await;
                return;
            }
            *setting = next;
            info!(
                "RS485 [{}] cfg updated: baud={} {}{}{} idle={}us turn={}us max={}",
                name,
                setting.baud_rate,
                setting.data_bits,
                setting.parity.as_str(),
                setting.stop_bits,
                setting.idle_timeout_us,
                setting.turnaround_us,
                setting.max_frame_len
            );
            let Some(n) = setting.write_json(&mut resp_buf[CTRL_HDR_LEN..]) else {
                send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_HW_IO, 0).await;
                return;
            };
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, STATUS_OK, n).await;
        }
        _ => {
            send_reply(resp_buf, src_mac, ch_id, ctrl_word, seq, ERR_UNSUPPORTED, 0).await;
        }
    }
}

async fn send_safe_stop_seq(
    name: &'static str,
    uart: &mut Uart<'static, Async>,
    setting: &Rs485Setting,
) {
    if setting.safe_stop_count == 0 {
        return;
    }
    info!(
        "RS485 [{}] sending safe_stop_seq ({} frames)",
        name, setting.safe_stop_count
    );
    for frame in &setting.safe_stop_seq[..setting.safe_stop_count] {
        if let Err(e) = uart.write(frame.as_bytes()).await {
            warn!("RS485 [{}] safe_stop tx err: {:?}", name, e);
        } else if setting.turnaround_us > 0 {
            Timer::after_micros(u64::from(setting.turnaround_us)).await;
        }
    }
}

#[embassy_executor::task(pool_size = 4)]
async fn rs485_port_task(
    name: &'static str,
    mut uart: Uart<'static, Async>,
    cfg_ch: &'static CfgChannel,
) -> ! {
    let port = net::register(FrameKind::Normal, name);
    ctrl::register_cfg(port.id(), CAP_CFG_SETTING, cfg_ch.sender());
    let cfg_rx = cfg_ch.receiver();
    let mut safe_stop_rx = ctrl::subscribe_safe_stop();

    let mut setting = Rs485Setting::default();
    let _ = apply_uart_config(&mut uart, &setting.to_usart_config());

    let mut resp_buf = [0u8; CFG_RESP_BUF_LEN];
    let mut rx_buf = [0u8; MAX_PAYLOAD_LEN];

    info!("RS485 [{}] ready (ch_id={})", name, port.id());

    loop {
        let max_len = usize::from(setting.max_frame_len).min(MAX_PAYLOAD_LEN);
        match select4(
            safe_stop_rx.changed(),
            cfg_rx.receive(),
            port.recv(),
            uart.read_until_idle(&mut rx_buf[..max_len]),
        )
        .await
        {
            Either4::First(_) => {
                if ctrl::channel_state(port.id()) != CH_STATE_DISABLED {
                    send_safe_stop_seq(name, &mut uart, &setting).await;
                }
            }
            Either4::Second(cfg_pkt) => {
                handle_cfg_pkt(name, port.id(), &mut uart, &mut setting, &mut resp_buf, cfg_pkt)
                    .await;
            }
            Either4::Third(data_pkt) => {
                let data = data_pkt.payload();
                if data.is_empty() || ctrl::is_safe_stop() {
                    continue;
                }
                match ctrl::channel_state(port.id()) {
                    CH_STATE_DISABLED => {}
                    CH_STATE_LOOPBACK => {
                        let _ = port.send(data).await;
                    }
                    _ => {
                        if let Err(e) = uart.write(data).await {
                            warn!("RS485 [{}] tx err: {:?}", name, e);
                        } else if setting.turnaround_us > 0 {
                            Timer::after_micros(u64::from(setting.turnaround_us)).await;
                        }
                    }
                }
            }
            Either4::Fourth(rx_res) => match rx_res {
                Ok(mut total) if total > 0 => {
                    // 若配置了软件断帧超时，则在该窗口内继续拼装同一帧数据，直到超时或达到上限
                    if setting.idle_timeout_us > 0 {
                        let gap = Duration::from_micros(u64::from(setting.idle_timeout_us));
                        while total < max_len {
                            match with_timeout(gap, uart.read_until_idle(&mut rx_buf[total..max_len]))
                                .await
                            {
                                Ok(Ok(n)) if n > 0 => total += n,
                                Ok(Ok(_)) => continue,
                                Ok(Err(e)) => {
                                    warn!("RS485 [{}] rx err: {:?}", name, e);
                                    break;
                                }
                                Err(_) => break,
                            }
                        }
                    }
                    if ctrl::channel_state(port.id()) == CH_STATE_ENABLED {
                        let _ = port.send(&rx_buf[..total]).await;
                    }
                }
                Ok(_) => {}
                Err(e) => {
                    warn!("RS485 [{}] rx err: {:?}", name, e);
                }
            },
        }
    }
}

/// 启动板载 4 路 RS-485 通道任务 (`usart1 / usart6 / uart4 / uart5`)
pub fn spawn_all(
    spawner: embassy_executor::Spawner,
    usart1: Uart<'static, Async>,
    usart6: Uart<'static, Async>,
    uart4: Uart<'static, Async>,
    uart5: Uart<'static, Async>,
) {
    spawner
        .spawn(rs485_port_task("usart1:rs485", usart1, &CFG_CH_USART1).unwrap());
    spawner
        .spawn(rs485_port_task("usart6:rs485", usart6, &CFG_CH_USART6).unwrap());
    spawner
        .spawn(rs485_port_task("uart4:rs485", uart4, &CFG_CH_UART4).unwrap());
    spawner
        .spawn(rs485_port_task("uart5:rs485", uart5, &CFG_CH_UART5).unwrap());
}
