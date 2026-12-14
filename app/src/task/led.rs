//! WS2812 状态灯异步控制任务（分层优先级系统状态指示）
//!
//! ## 状态优先级与灯效定义（高优先级覆盖低优先级，清除后自动回落）
//! | 优先级 | 状态 | 灯效 | 说明 |
//! | :---: | :--- | :--- | :--- |
//! | 1 | OTA 错误 / 试运行超时 | 红灯快闪 (150ms) | 擦写失败、CRC 校验失败或即将回退 |
//! | 2 | OTA 擦除 / 写入中 | 黄灯亮 / 明暗交替 | 正在刷写非活动 Bank，请勿断电 |
//! | 3 | OTA 校验通过待重启 | 绿灯快闪 (200ms) | 新固件已就绪，等待重启激活 |
//! | 4 | OTA 试运行待确认 | 青灯慢闪 (500ms) | 新固件试运行中，等待链路或上位机确认 |
//! | 5 | 系统重启中 (`REBOOT`) | 白灯常亮 | 即将执行软复位 |
//! | 6 | 安全停机 (`SAFE_STOP`) | 红灯闪烁 (300ms) | 看门狗超时、断链保护或上位机急停 |
//! | 7 | 以太网断链 (`Link Down`) | 蓝灯慢闪 (500ms) | 系统已启动，等待以太网物理链路 UP |
//! | 8 | 链路正常待机 (`INIT/READY`) | 蓝灯常亮 | 链路已通，等待上位机配置并切入 `RUN` |
//! | 9 | 正常运行 (`RUN`) | 绿灯常亮 | 链路正常且处于透传运行态 |

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_futures::select::{Either, select};
use embassy_stm32::peripherals::{GPDMA1_CH1, TIM2};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Timer};

use crate::{
    board::Irqs,
    driver::ws2812::{self, Rgb, Ws2812},
    net::proto::{STATE_READY, STATE_REBOOT, STATE_RUN, STATE_SAFE_STOP},
};

/// OTA 覆盖层灯效状态
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OtaLedState {
    /// 无 OTA 活动（按系统运行态与链路状态显示）
    None = 0,
    /// 新固件试运行中，等待确认
    PendingTrial = 1,
    /// 正在擦除 Flash
    Erasing = 2,
    /// 正在写入分片（亮态）
    WritingBright = 3,
    /// 正在写入分片（暗态）
    WritingDim = 4,
    /// 校验通过并已挂起，等待重启生效
    Staged = 5,
    /// 擦写或校验失败 / 试运行超时
    Error = 6,
}

impl OtaLedState {
    const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::PendingTrial,
            2 => Self::Erasing,
            3 => Self::WritingBright,
            4 => Self::WritingDim,
            5 => Self::Staged,
            6 => Self::Error,
            _ => Self::None,
        }
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
enum Pattern {
    Solid(Rgb),
    Blink { on: Rgb, off: Rgb, half_period_ms: u64 },
}

static BRIGHTNESS: AtomicU8 = AtomicU8::new(10);
static LINK_UP: AtomicBool = AtomicBool::new(false);
static NODE_STATE: AtomicU8 = AtomicU8::new(STATE_READY);
static OTA_STATE: AtomicU8 = AtomicU8::new(OtaLedState::None as u8);
static LED_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// 更新全局亮度百分比 `0..=100`（无锁非阻塞，可在任意任务中调用）
pub fn set_brightness(percent: u8) {
    BRIGHTNESS.store(percent.min(100), Ordering::Relaxed);
    LED_SIGNAL.signal(());
}

/// 更新以太网物理链路状态（由 `task::net` 在链路 UP/DOWN 切换时调用）
pub fn set_link_up(up: bool) {
    if LINK_UP.swap(up, Ordering::Relaxed) != up {
        LED_SIGNAL.signal(());
    }
}

/// 更新节点运行态（由 `task::ctrl` 在状态跃迁或重启前调用）
pub fn set_node_state(state: u8) {
    if NODE_STATE.swap(state, Ordering::Relaxed) != state {
        LED_SIGNAL.signal(());
    }
}

/// 更新 OTA 指示状态（高优先级覆盖；设为 `OtaLedState::None` 时自动恢复当前系统状态灯）
pub fn set_ota_state(state: OtaLedState) {
    if OTA_STATE.swap(state as u8, Ordering::Relaxed) != state as u8 {
        LED_SIGNAL.signal(());
    }
}

fn resolve_pattern() -> Pattern {
    match OtaLedState::from_u8(OTA_STATE.load(Ordering::Relaxed)) {
        OtaLedState::Error => Pattern::Blink {
            on: Rgb::RED,
            off: Rgb::BLACK,
            half_period_ms: 150,
        },
        OtaLedState::Erasing | OtaLedState::WritingBright => Pattern::Solid(Rgb::YELLOW),
        OtaLedState::WritingDim => Pattern::Solid(Rgb::new(64, 40, 0)),
        OtaLedState::Staged => Pattern::Blink {
            on: Rgb::GREEN,
            off: Rgb::BLACK,
            half_period_ms: 200,
        },
        OtaLedState::PendingTrial => Pattern::Blink {
            on: Rgb::CYAN,
            off: Rgb::BLACK,
            half_period_ms: 500,
        },
        OtaLedState::None => match NODE_STATE.load(Ordering::Relaxed) {
            STATE_REBOOT => Pattern::Solid(Rgb::WHITE),
            STATE_SAFE_STOP => Pattern::Blink {
                on: Rgb::RED,
                off: Rgb::BLACK,
                half_period_ms: 300,
            },
            state => {
                if !LINK_UP.load(Ordering::Relaxed) {
                    Pattern::Blink {
                        on: Rgb::BLUE,
                        off: Rgb::BLACK,
                        half_period_ms: 500,
                    }
                } else if state == STATE_RUN {
                    Pattern::Solid(Rgb::GREEN)
                } else {
                    Pattern::Solid(Rgb::BLUE)
                }
            }
        },
    }
}

#[embassy_executor::task]
pub async fn led_task(
    mut led: Ws2812<'static, TIM2, GPDMA1_CH1, Irqs, { ws2812::buf_len(1) }>,
) -> ! {
    let mut last_pattern: Option<Pattern> = None;
    let mut phase_on = true;

    loop {
        let pattern = resolve_pattern();
        let brightness = BRIGHTNESS.load(Ordering::Relaxed);
        led.set_brightness(brightness);

        if last_pattern != Some(pattern) {
            last_pattern = Some(pattern);
            phase_on = true;
        }

        match pattern {
            Pattern::Solid(color) => {
                led.write(&[color]).await;
                LED_SIGNAL.wait().await;
            }
            Pattern::Blink {
                on,
                off,
                half_period_ms,
            } => {
                led.write(&[if phase_on { on } else { off }]).await;
                match select(
                    LED_SIGNAL.wait(),
                    Timer::after(Duration::from_millis(half_period_ms)),
                )
                .await
                {
                    Either::First(()) => {}
                    Either::Second(()) => {
                        phase_on = !phase_on;
                    }
                }
            }
        }
    }
}
