//! 二层以太网 OTA 固件升级任务（消费 `task::ctrl` 路由的 `ChId = 0xFF` `CFG_BLOCK` 帧）
//!
//! 负责：
//! 1. 处理 `CFG_BLOCK (0x0203 / 0x1203)`（`RAW` / `ERASE` / `VERIFY`）与 16B 四字对齐写入；
//! 2. 周期刷新硬件 IWDG（兼容 Bootloader 试运行 8s 看门狗）；
//! 3. 试运行固件在网口稳定 Up 3s 或收到任意有效控制帧后自动调用 `confirm_boot()` 转正。

use core::sync::atomic::{AtomicBool, Ordering};

use boot_meta::image::validate_slot_image;
use boot_meta::layout::{
    APP_SLOT_OFFSET, APP_SLOT_SIZE, DEFAULT_MAX_TRIALS, FLASH_WRITE_SIZE, INACTIVE_SLOT_ADDR,
    PhysBank, SECTOR_SIZE,
};
use boot_meta::meta::{BootFlash, FlashError, SlotState, confirm_boot, load_meta, stage_ota};
use cortex_m::peripheral::SCB;
use defmt::{info, warn};
use embassy_futures::{select::{Either, select}, yield_now};
use embassy_time::{Duration, Instant, Ticker};

use crate::board::feed_iwdg;
use crate::driver::flash::OtaFlash;
use crate::net::{self, CH_SYSTEM, MAX_PAYLOAD_LEN, Packet, proto::*};
use crate::task::{
    ctrl::ota_receiver,
    led::{self, OtaLedState},
};

const BLOCK_HDR_LEN: usize = 12;
const MAX_BLOCK_DATA: usize = MAX_PAYLOAD_LEN - CTRL_HDR_LEN - BLOCK_HDR_LEN; // 1474

const MODE_RAW: u8 = 0x00;
const MODE_ERASE: u8 = 0x01;
const MODE_VERIFY: u8 = 0x02;
const ERASE_MAGIC: u32 = 0x4552_4153; // "ERAS" (LE)

const IWDG_FEED_INTERVAL: Duration = Duration::from_secs(1);
const TRIAL_CONFIRM_LINK_UP_DURATION: Duration = Duration::from_secs(3);
const TRIAL_CONFIRM_TIMEOUT: Duration = Duration::from_secs(30);

/// 上位机通信活跃标志（由 `task::ctrl` 在收到任意合法控制帧时置位，用于试运行快速转正）
static HOST_ACTIVE: AtomicBool = AtomicBool::new(false);

#[inline]
pub fn notify_host_activity() {
    HOST_ACTIVE.store(true, Ordering::Release);
}

// =============================================================================
// 16 字节四字拼装缓冲器（满足 STM32H5 128-bit ECC 不可覆写约束）
// =============================================================================

struct QuadwordWriter {
    base: Option<u32>,
    buf: [u8; FLASH_WRITE_SIZE],
    mask: u16,
}

impl QuadwordWriter {
    const fn new() -> Self {
        Self {
            base: None,
            buf: [0xFF; FLASH_WRITE_SIZE],
            mask: 0,
        }
    }

    fn reset(&mut self) {
        self.base = None;
        self.mask = 0;
    }

    fn flush(&mut self, flash: &mut OtaFlash) -> Result<(), FlashError> {
        if let Some(base) = self.base.take() {
            let res = flash.write_inactive_quadword(base, &self.buf);
            self.mask = 0;
            res
        } else {
            Ok(())
        }
    }

    fn write(&mut self, flash: &mut OtaFlash, mut addr: u32, mut data: &[u8]) -> Result<(), FlashError> {
        while !data.is_empty() {
            let qw_base = addr & !(FLASH_WRITE_SIZE as u32 - 1);
            let off = (addr as usize) & (FLASH_WRITE_SIZE - 1);
            let take = (FLASH_WRITE_SIZE - off).min(data.len());

            if off == 0 && take == FLASH_WRITE_SIZE && self.base != Some(qw_base) {
                self.flush(flash)?;
                let qw: &[u8; FLASH_WRITE_SIZE] = data[..FLASH_WRITE_SIZE].try_into().unwrap();
                flash.write_inactive_quadword(qw_base, qw)?;
            } else {
                if self.base != Some(qw_base) {
                    self.flush(flash)?;
                    self.base = Some(qw_base);
                    self.buf.fill(0xFF);
                    self.mask = 0;
                }
                self.buf[off..off + take].copy_from_slice(&data[..take]);
                for i in off..off + take {
                    self.mask |= 1u16 << i;
                }
                if self.mask == u16::MAX {
                    self.flush(flash)?;
                }
            }

            addr += take as u32;
            data = &data[take..];
        }
        Ok(())
    }
}

// =============================================================================
// 试运行确认辅助与 CFG_BLOCK 处理
// =============================================================================

fn check_trial_boot(flash: &OtaFlash) -> bool {
    if cfg!(feature = "standalone") {
        return false;
    }
    let active = PhysBank::active(flash.swapped());
    matches!(
        load_meta(flash),
        Some((_, rec)) if rec.active() == active && rec.slot_state() == SlotState::PendingTrial
    )
}

fn try_confirm_boot(flash: &mut OtaFlash, pending_confirm: &mut bool) {
    if !*pending_confirm {
        return;
    }
    match confirm_boot(flash) {
        Ok(_) => {
            *pending_confirm = false;
            led::set_ota_state(OtaLedState::None);
            info!(
                "OTA: trial boot confirmed (active bank={})",
                PhysBank::active(flash.swapped()) as u8
            );
        }
        Err(_) => warn!("OTA: confirm_boot failed"),
    }
}

async fn handle_cfg_block(
    flash: &mut OtaFlash,
    writer: &mut QuadwordWriter,
    write_blink: &mut bool,
    is_write: bool,
    body: &[u8],
    resp_body: &mut [u8],
) -> Result<usize, u8> {
    if cfg!(feature = "standalone") {
        return Err(ERR_UNSUPPORTED);
    }
    if body.len() < BLOCK_HDR_LEN {
        return Err(ERR_BAD_FRAME);
    }

    let space = body[0];
    let mode = body[1];
    let addr = u32::from_le_bytes([body[4], body[5], body[6], body[7]]);
    let len = u32::from_le_bytes([body[8], body[9], body[10], body[11]]);
    let data = &body[BLOCK_HDR_LEN..];

    if space != 0 {
        return Err(ERR_INVALID_ARG);
    }
    let end = addr.checked_add(len).ok_or(ERR_INVALID_ARG)?;
    if len == 0 || end > APP_SLOT_SIZE {
        return Err(ERR_INVALID_ARG);
    }

    resp_body[..BLOCK_HDR_LEN].copy_from_slice(&body[..BLOCK_HDR_LEN]);

    match (mode, is_write) {
        (MODE_RAW, false) => {
            let n = len as usize;
            if !data.is_empty() || n > MAX_BLOCK_DATA {
                return Err(ERR_INVALID_ARG);
            }
            writer.flush(flash).map_err(|_| ERR_HW_IO)?;
            flash
                .read_inactive(addr, &mut resp_body[BLOCK_HDR_LEN..BLOCK_HDR_LEN + n])
                .map_err(|_| ERR_HW_IO)?;
            Ok(BLOCK_HDR_LEN + n)
        }
        (MODE_RAW, true) => {
            let n = len as usize;
            if n > MAX_BLOCK_DATA || data.len() != n {
                return Err(ERR_BAD_FRAME);
            }
            writer.write(flash, addr, data).map_err(|_| ERR_HW_IO)?;
            *write_blink = !*write_blink;
            led::set_ota_state(if *write_blink {
                OtaLedState::WritingBright
            } else {
                OtaLedState::WritingDim
            });
            Ok(BLOCK_HDR_LEN)
        }
        (MODE_ERASE, false) => Err(ERR_UNSUPPORTED),
        (MODE_ERASE, true) => {
            if data.len() != 4
                || u32::from_le_bytes([data[0], data[1], data[2], data[3]]) != ERASE_MAGIC
            {
                return Err(ERR_INVALID_ARG);
            }
            writer.reset();
            led::set_ota_state(OtaLedState::Erasing);

            let first_sec = ((APP_SLOT_OFFSET + addr) / SECTOR_SIZE) as u8;
            let last_sec = ((APP_SLOT_OFFSET + end - 1) / SECTOR_SIZE) as u8;
            info!(
                "OTA: erasing inactive sectors {}..={} (addr=0x{:x}, len={})",
                first_sec, last_sec, addr, len
            );
            for sec in first_sec..=last_sec {
                flash.erase_inactive_sector(sec).map_err(|_| ERR_HW_IO)?;
                feed_iwdg();
                yield_now().await;
            }
            Ok(BLOCK_HDR_LEN)
        }
        (MODE_VERIFY, false) => {
            if !data.is_empty() {
                return Err(ERR_INVALID_ARG);
            }
            writer.flush(flash).map_err(|_| ERR_HW_IO)?;
            let crc = flash.crc32_inactive(addr, len).map_err(|_| ERR_HW_IO)?;
            resp_body[BLOCK_HDR_LEN..BLOCK_HDR_LEN + 4].copy_from_slice(&crc.to_le_bytes());
            Ok(BLOCK_HDR_LEN + 4)
        }
        (MODE_VERIFY, true) => {
            if data.len() != 4 {
                return Err(ERR_BAD_FRAME);
            }
            let expected_crc = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            writer.flush(flash).map_err(|_| ERR_HW_IO)?;

            let actual_crc = flash.crc32_inactive(addr, len).map_err(|_| ERR_HW_IO)?;
            if actual_crc != expected_crc {
                warn!(
                    "OTA: CRC32 mismatch (expected=0x{:08x}, actual=0x{:08x})",
                    expected_crc, actual_crc
                );
                return Err(ERR_VERIFY_FAIL);
            }
            if validate_slot_image(flash, INACTIVE_SLOT_ADDR).is_none() {
                warn!("OTA: inactive slot ImageHeader / vector validation failed");
                return Err(ERR_VERIFY_FAIL);
            }
            stage_ota(flash, DEFAULT_MAX_TRIALS).map_err(|_| ERR_HW_IO)?;
            led::set_ota_state(OtaLedState::Staged);
            info!(
                "OTA: image verified & staged (crc=0x{:08x}, trials={})",
                actual_crc, DEFAULT_MAX_TRIALS
            );
            Ok(BLOCK_HDR_LEN)
        }
        _ => Err(ERR_INVALID_ARG),
    }
}

async fn handle_ota_packet(
    flash: &mut OtaFlash,
    writer: &mut QuadwordWriter,
    write_blink: &mut bool,
    pending_confirm: &mut bool,
    resp_buf: &mut [u8; MAX_PAYLOAD_LEN],
    pkt: Packet,
) {
    let payload = pkt.payload();
    if payload.len() < CTRL_HDR_LEN {
        return;
    }

    let ctrl_word = u16::from_le_bytes([payload[0], payload[1]]);
    let seq = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
    let is_write = (ctrl_word & !FLAG_NO_ACK) == CTRL_CFG_BLOCK_SET;

    try_confirm_boot(flash, pending_confirm);

    match handle_cfg_block(
        flash,
        writer,
        write_blink,
        is_write,
        &payload[CTRL_HDR_LEN..],
        &mut resp_buf[CTRL_HDR_LEN..],
    )
    .await
    {
        Ok(n) => {
            send_reply(resp_buf, pkt.src_mac(), CH_SYSTEM, ctrl_word, seq, STATUS_OK, n).await;
        }
        Err(code) => {
            if matches!(code, ERR_VERIFY_FAIL | ERR_HW_IO) {
                led::set_ota_state(OtaLedState::Error);
            }
            send_reply(resp_buf, pkt.src_mac(), CH_SYSTEM, ctrl_word, seq, code, 0).await;
        }
    }
}

/// OTA 固件升级与试运行守护任务
#[embassy_executor::task]
pub async fn update_task() -> ! {
    feed_iwdg();

    let mut flash = OtaFlash;
    let mut writer = QuadwordWriter::new();
    let mut write_blink = false;
    let mut resp_buf = [0u8; MAX_PAYLOAD_LEN];

    let mut pending_confirm = check_trial_boot(&flash);
    let trial_started = Instant::now();
    let mut link_up_since: Option<Instant> = None;

    if pending_confirm {
        led::set_ota_state(OtaLedState::PendingTrial);
        info!(
            "OTA: running in PendingTrial (active bank={}), waiting link/cmd to confirm (timeout={}s)",
            PhysBank::active(flash.swapped()) as u8,
            TRIAL_CONFIRM_TIMEOUT.as_secs()
        );
    }

    let ota_rx = ota_receiver();
    let mut ticker = Ticker::every(IWDG_FEED_INTERVAL);

    loop {
        match select(ota_rx.receive(), ticker.next()).await {
            Either::First(pkt) => {
                handle_ota_packet(
                    &mut flash,
                    &mut writer,
                    &mut write_blink,
                    &mut pending_confirm,
                    &mut resp_buf,
                    pkt,
                )
                .await;
            }
            Either::Second(()) => {
                if pending_confirm {
                    if HOST_ACTIVE.load(Ordering::Acquire) {
                        try_confirm_boot(&mut flash, &mut pending_confirm);
                    } else if net::is_link_up() {
                        let since = *link_up_since.get_or_insert_with(Instant::now);
                        if since.elapsed() >= TRIAL_CONFIRM_LINK_UP_DURATION {
                            try_confirm_boot(&mut flash, &mut pending_confirm);
                        }
                    } else {
                        link_up_since = None;
                    }

                    if pending_confirm && trial_started.elapsed() >= TRIAL_CONFIRM_TIMEOUT {
                        led::set_ota_state(OtaLedState::Error);
                        warn!(
                            "OTA: trial confirm timed out after {}s, resetting for fallback",
                            TRIAL_CONFIRM_TIMEOUT.as_secs()
                        );
                        embassy_time::Timer::after_millis(20).await;
                        SCB::sys_reset();
                    }
                }

                feed_iwdg();
            }
        }
    }
}
