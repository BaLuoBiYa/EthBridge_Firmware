//! FDCAN1 <-> FDCAN2 极限速率与可靠性测试任务
//!
//! - 经典 CAN: 1 Mbps (8 字节/帧, 双向各 200 帧)
//! - CAN FD (BRS): 1 Mbps 仲裁 + 5 Mbps 数据段 (64 字节/帧, 开启 TDC, 双向各 200 帧)

use defmt::{error, info, warn};
use embassy_futures::join::join;
use embassy_stm32::{
    can::{
        Can, Frame,
        config::FrameTransmissionConfig,
        frame::{FdFrame, Header},
    },
    pac,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};

use crate::board::{self, Fdcan1Hw, Fdcan2Hw};

const TEST_ROUNDS: usize = 200;

async fn test_classic_dir(
    label: &str,
    tx_can: &mut Can<'_>,
    rx_can: &mut Can<'_>,
    base_id: u16,
) -> (usize, usize, usize) {
    let mut ok = 0usize;
    let mut timeouts = 0usize;
    let mut errors = 0usize;
    let mut logged_first = false;

    for round in 0..TEST_ROUNDS {
        let std_id = base_id + (round as u16 & 0x0F);
        let mut payload = [0u8; 8];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = ((round.wrapping_mul(17) + i * 31) & 0xFF) as u8;
        }
        let frame = Frame::new_standard(std_id, &payload).unwrap();

        let (rx_res, _) = join(
            with_timeout(Duration::from_millis(50), rx_can.read()),
            tx_can.write(&frame),
        )
        .await;

        match rx_res {
            Ok(Ok(env)) => {
                if env.frame.data() == payload {
                    ok += 1;
                } else {
                    errors += 1;
                    if !logged_first {
                        error!("CAN Classic [{}] round {} mismatch", label, round);
                        logged_first = true;
                    }
                }
            }
            Ok(Err(e)) => {
                errors += 1;
                if !logged_first {
                    error!("CAN Classic [{}] round {} bus err: {:?}", label, round, e);
                    logged_first = true;
                }
            }
            Err(_) => {
                timeouts += 1;
                if !logged_first {
                    error!("CAN Classic [{}] round {} rx timeout", label, round);
                    logged_first = true;
                }
            }
        }
    }

    (ok, timeouts, errors)
}

async fn test_fd_dir(
    label: &str,
    tx_can: &mut Can<'_>,
    rx_can: &mut Can<'_>,
    base_id: u16,
) -> (usize, usize, usize) {
    let mut ok = 0usize;
    let mut timeouts = 0usize;
    let mut errors = 0usize;
    let mut logged_first = false;

    for round in 0..TEST_ROUNDS {
        let std_id = base_id + (round as u16 & 0x0F);
        let mut payload = [0u8; 64];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = ((round.wrapping_mul(37) ^ i.wrapping_mul(13)) & 0xFF) as u8;
        }
        let id = embedded_can::Id::Standard(embedded_can::StandardId::new(std_id).unwrap());
        let hdr = Header::new_fd(id, payload.len() as u8, false, true);
        let frame = FdFrame::new(hdr, &payload).unwrap();

        let (rx_res, _) = join(
            with_timeout(Duration::from_millis(50), rx_can.read_fd()),
            tx_can.write_fd(&frame),
        )
        .await;

        match rx_res {
            Ok(Ok(env)) => {
                if env.frame.data() == payload {
                    ok += 1;
                } else {
                    errors += 1;
                    if !logged_first {
                        error!("CAN-FD [{}] round {} mismatch", label, round);
                        logged_first = true;
                    }
                }
            }
            Ok(Err(e)) => {
                errors += 1;
                if !logged_first {
                    error!("CAN-FD [{}] round {} bus err: {:?}", label, round, e);
                    logged_first = true;
                }
            }
            Err(_) => {
                timeouts += 1;
                if !logged_first {
                    error!("CAN-FD [{}] round {} rx timeout", label, round);
                    logged_first = true;
                }
            }
        }
    }

    (ok, timeouts, errors)
}

#[embassy_executor::task]
pub async fn task(mut fdcan1: Fdcan1Hw, mut fdcan2: Fdcan2Hw) {
    Timer::after_millis(50).await;

    let mut fdcan1 = fdcan1.make_configurator();
    let mut fdcan2 = fdcan2.make_configurator();

    // 仲裁段 1 Mbps (经典 CAN 上限), 数据段 5 Mbps (CAN FD + BRS + TDC)
    let nbtr = board::calc_nominal_bit_timing(1_000_000).unwrap();
    let (dbtr, tdco) = board::calc_data_bit_timing(5_000_000, true).unwrap();

    for fdcan in [&mut fdcan1, &mut fdcan2] {
        let cfg = fdcan
            .config()
            .set_nominal_bit_timing(nbtr)
            .set_data_bit_timing(dbtr)
            .set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        fdcan.set_config(cfg);
    }

    info!("CAN upper-limit test start (Arbitration=1Mbps, FD Data=5Mbps, TDC={:?})...", tdco);

    let mut can1 = fdcan1.into_normal_mode();
    let mut can2 = fdcan2.into_normal_mode();
    board::apply_fdcan_tdc(pac::FDCAN1, tdco);
    board::apply_fdcan_tdc(pac::FDCAN2, tdco);
    Timer::after_millis(10).await;

    // 1. 经典 CAN 1 Mbps (8B/帧)
    let t0 = Instant::now();
    let (ok12, to12, err12) = test_classic_dir("CAN1->CAN2", &mut can1, &mut can2, 0x100).await;
    let (ok21, to21, err21) = test_classic_dir("CAN2->CAN1", &mut can2, &mut can1, 0x200).await;
    let classic_ms = t0.elapsed().as_millis();
    if ok12 == TEST_ROUNDS && ok21 == TEST_ROUNDS && err12 == 0 && err21 == 0 {
        info!(
            "CAN Classic @ 1 Mbps: PASS ({}x8B/dir, {} ms)",
            TEST_ROUNDS, classic_ms
        );
    } else {
        warn!(
            "CAN Classic @ 1 Mbps: FAIL ({} ms) | 1->2 ok={}/{} to={} err={} | 2->1 ok={}/{} to={} err={}",
            classic_ms, ok12, TEST_ROUNDS, to12, err12, ok21, TEST_ROUNDS, to21, err21
        );
    }

    // 2. CAN FD 5 Mbps BRS (64B/帧)
    let t1 = Instant::now();
    let (fok12, fto12, ferr12) = test_fd_dir("FD1->FD2", &mut can1, &mut can2, 0x300).await;
    let (fok21, fto21, ferr21) = test_fd_dir("FD2->FD1", &mut can2, &mut can1, 0x400).await;
    let fd_ms = t1.elapsed().as_millis();
    if fok12 == TEST_ROUNDS && fok21 == TEST_ROUNDS && ferr12 == 0 && ferr21 == 0 {
        info!(
            "CAN-FD @ 1M/5M bps: PASS ({}x64B/dir, {} ms)",
            TEST_ROUNDS, fd_ms
        );
    } else {
        warn!(
            "CAN-FD @ 1M/5M bps: FAIL ({} ms) | 1->2 ok={}/{} to={} err={} | 2->1 ok={}/{} to={} err={}",
            fd_ms, fok12, TEST_ROUNDS, fto12, ferr12, fok21, TEST_ROUNDS, fto21, ferr21
        );
    }
}
