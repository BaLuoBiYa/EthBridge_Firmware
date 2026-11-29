//! WS2812 状态灯异步控制任务

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::peripherals::{GPDMA1_CH1, TIM2};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};

use crate::{
    board::Irqs,
    driver::ws2812::{self, Rgb, Ws2812},
};

const fn pack(color: Rgb, brightness: u8) -> u32 {
    ((brightness as u32) << 24) | ((color.r as u32) << 16) | ((color.g as u32) << 8) | (color.b as u32)
}

const fn unpack(val: u32) -> (Rgb, u8) {
    let brightness = (val >> 24) as u8;
    let color = Rgb::new((val >> 16) as u8, (val >> 8) as u8, val as u8);
    (color, brightness)
}

static LED_STATE: AtomicU32 = AtomicU32::new(pack(Rgb::BLACK, 10));
static LED_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// 更新 LED 颜色（保留当前亮度，无锁非阻塞，可在任意任务中调用）
pub fn set_color(color: Rgb) {
    let rgb_bits = pack(color, 0);
    let _ = LED_STATE.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |old| {
        Some((old & 0xFF00_0000) | rgb_bits)
    });
    LED_SIGNAL.signal(());
}

/// 更新 LED 亮度百分比 `0..=100`（保留当前颜色，无锁非阻塞，可在任意任务中调用）
pub fn set_brightness(percent: u8) {
    let p = percent.min(100) as u32;
    let _ = LED_STATE.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |old| {
        Some((old & 0x00FF_FFFF) | (p << 24))
    });
    LED_SIGNAL.signal(());
}

#[embassy_executor::task]
pub async fn led_task(
    mut led: Ws2812<'static, TIM2, GPDMA1_CH1, Irqs, { ws2812::buf_len(1) }>,
) -> ! {
    loop {
        LED_SIGNAL.wait().await;
        let (color, brightness) = unpack(LED_STATE.load(Ordering::Relaxed));
        led.set_brightness(brightness);
        led.write(&[color]).await;
    }
}
