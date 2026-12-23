//! RS-485 双向回环通信自检与高速波特率阶梯压测任务
//!
//! 硬件短接拓扑（自动换向 RS-485 收发器）：
//! - USART1 <-> USART6
//! - UART4  <-> UART5

use defmt::{error, info, warn};
use embassy_futures::join::join;
use embassy_stm32::{
    mode::Async,
    usart::{Uart, UartRx, UartTx},
};
use embassy_time::{Duration, Instant, Timer, with_timeout};

const SWEEP_ROUNDS: usize = 20;
const SWEEP_PKT_LEN: usize = 256;

const STRESS_ROUNDS: usize = 200;
const STRESS_PKT_LEN: usize = 512;

#[derive(Default)]
struct DirStats {
    ok_rounds: usize,
    tx_errs: usize,
    rx_errs: usize,
    timeouts: usize,
    mismatch_rounds: usize,
    mismatch_bytes: usize,
}

impl DirStats {
    fn is_all_pass(&self, expected_rounds: usize) -> bool {
        self.ok_rounds == expected_rounds
            && self.tx_errs == 0
            && self.rx_errs == 0
            && self.timeouts == 0
            && self.mismatch_rounds == 0
    }
}

async fn drain_rx(rx: &mut UartRx<'_, Async>) {
    let mut junk = [0u8; 64];
    let _ = with_timeout(Duration::from_millis(2), rx.read_until_idle(&mut junk)).await;
}

async fn test_one_way(
    label: &str,
    tx: &mut UartTx<'_, Async>,
    rx: &mut UartRx<'_, Async>,
    rounds: usize,
    pkt_len: usize,
    turnaround_us: u64,
    abort_on_fail: bool,
) -> DirStats {
    let mut tx_buf = [0u8; STRESS_PKT_LEN];
    let mut rx_buf = [0u8; STRESS_PKT_LEN];
    let tx_slice = &mut tx_buf[..pkt_len];
    let rx_slice = &mut rx_buf[..pkt_len];
    let mut stats = DirStats::default();
    let mut logged_first_err = false;

    for round in 0..rounds {
        for (i, b) in tx_slice.iter_mut().enumerate() {
            *b = ((round.wrapping_mul(37) ^ i.wrapping_mul(13) ^ (i >> 3)) & 0xFF) as u8;
        }
        rx_slice.fill(0);

        // 必须先 poll rx.read() 使 RX DMA 就绪，再启动 tx.write()，避免高速率下漏掉首字节
        let (rx_res, tx_res) = join(
            with_timeout(Duration::from_millis(20), rx.read(rx_slice)),
            tx.write(tx_slice),
        )
        .await;

        let mut failed = false;
        if let Err(e) = tx_res {
            stats.tx_errs += 1;
            failed = true;
            if !logged_first_err {
                error!("RS485 [{}] round {} tx err: {:?}", label, round, e);
                logged_first_err = true;
            }
            drain_rx(rx).await;
        } else {
            match rx_res {
                Ok(Ok(())) => {
                    if rx_slice == tx_slice {
                        stats.ok_rounds += 1;
                    } else {
                        stats.mismatch_rounds += 1;
                        failed = true;
                        let bad_bytes = rx_slice
                            .iter()
                            .zip(tx_slice.iter())
                            .filter(|(a, b)| a != b)
                            .count();
                        stats.mismatch_bytes += bad_bytes;
                        if !logged_first_err {
                            error!(
                                "RS485 [{}] round {} mismatch ({}B): rx[0..4]={:02x} exp={:02x}",
                                label,
                                round,
                                bad_bytes,
                                &rx_slice[..4],
                                &tx_slice[..4]
                            );
                            logged_first_err = true;
                        }
                    }
                }
                Ok(Err(e)) => {
                    stats.rx_errs += 1;
                    failed = true;
                    if !logged_first_err {
                        error!("RS485 [{}] round {} rx err: {:?}", label, round, e);
                        logged_first_err = true;
                    }
                    drain_rx(rx).await;
                }
                Err(_) => {
                    stats.timeouts += 1;
                    failed = true;
                    if !logged_first_err {
                        error!("RS485 [{}] round {} rx timeout", label, round);
                        logged_first_err = true;
                    }
                    drain_rx(rx).await;
                }
            }
        }

        if failed && abort_on_fail {
            break;
        }

        Timer::after_micros(turnaround_us).await;
    }

    stats
}

async fn run_pair_test(
    name: &str,
    a: &mut Uart<'static, Async>,
    b: &mut Uart<'static, Async>,
    baudrate: u32,
    rounds: usize,
    pkt_len: usize,
    turnaround_us: u64,
    abort_on_fail: bool,
) -> bool {
    if let Err(e) = a.set_baudrate(baudrate) {
        error!("RS485 [{}] set_baudrate({}) A err: {:?}", name, baudrate, e);
        return false;
    }
    if let Err(e) = b.set_baudrate(baudrate) {
        error!("RS485 [{}] set_baudrate({}) B err: {:?}", name, baudrate, e);
        return false;
    }

    Timer::after_millis(2).await;
    {
        let (_, rx_a) = a.split_ref();
        drain_rx(rx_a).await;
        let (_, rx_b) = b.split_ref();
        drain_rx(rx_b).await;
    }

    let t0 = Instant::now();
    let ab = {
        let (tx_a, _) = a.split_ref();
        let (_, rx_b) = b.split_ref();
        test_one_way("A->B", tx_a, rx_b, rounds, pkt_len, turnaround_us, abort_on_fail).await
    };

    Timer::after_millis(2).await;

    let ba = {
        let (_, rx_a) = a.split_ref();
        let (tx_b, _) = b.split_ref();
        test_one_way("B->A", tx_b, rx_a, rounds, pkt_len, turnaround_us, abort_on_fail).await
    };
    let elapsed_ms = t0.elapsed().as_millis();

    let total_bytes = rounds * pkt_len * 2;
    if ab.is_all_pass(rounds) && ba.is_all_pass(rounds) {
        info!(
            "RS485 [{}] @ {} bps: PASS ({}B, {}x{}B/dir, {} ms)",
            name, baudrate, total_bytes, rounds, pkt_len, elapsed_ms
        );
        true
    } else {
        warn!(
            "RS485 [{}] @ {} bps: FAIL ({} ms) | A->B ok={}/{} to={} err={} mis={} | B->A ok={}/{} to={} err={} mis={}",
            name,
            baudrate,
            elapsed_ms,
            ab.ok_rounds,
            rounds,
            ab.timeouts,
            ab.rx_errs,
            ab.mismatch_rounds,
            ba.ok_rounds,
            rounds,
            ba.timeouts,
            ba.rx_errs,
            ba.mismatch_rounds
        );
        false
    }
}

async fn sweep_and_stress_pair(
    name: &str,
    a: &mut Uart<'static, Async>,
    b: &mut Uart<'static, Async>,
) {
    let mut max_ok_baud = 0u32;
    for &baud in &[8_000_000, 10_000_000, 12_500_000, 15_625_000, 16_000_000, 20_000_000] {
        if run_pair_test(name, a, b, baud, SWEEP_ROUNDS, SWEEP_PKT_LEN, 200, true).await {
            max_ok_baud = baud;
        } else {
            break;
        }
    }

    if max_ok_baud > 0 {
        info!("RS485 [{}] stress test @ {} bps...", name, max_ok_baud);
        run_pair_test(
            name,
            a,
            b,
            max_ok_baud,
            STRESS_ROUNDS,
            STRESS_PKT_LEN,
            200,
            false,
        )
        .await;
    }
}

#[embassy_executor::task]
pub async fn task(
    mut usart1: Uart<'static, Async>,
    mut usart6: Uart<'static, Async>,
    mut uart4: Uart<'static, Async>,
    mut uart5: Uart<'static, Async>,
) {
    Timer::after_millis(50).await;
    info!("RS485 speed sweep & reliability test start...");

    sweep_and_stress_pair("USART1 <-> USART6", &mut usart1, &mut usart6).await;
    sweep_and_stress_pair("UART4  <-> UART5 ", &mut uart4, &mut uart5).await;

    info!("RS485 test finished.");
}
