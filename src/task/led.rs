//! WS2812 状态灯异步控制任务

use embassy_stm32::peripherals::{GPDMA1_CH1, TIM2};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};

use crate::{
    board::Irqs,
    driver::ws2812::{self, Rgb, Ws2812},
};

static LED_SIGNAL: Signal<CriticalSectionRawMutex, Rgb> = Signal::new();

/// 向 LED 任务发送颜色更新指令（非阻塞，可在任意任务中调用）
pub fn set_color(color: Rgb) {
    LED_SIGNAL.signal(color);
}

#[embassy_executor::task]
pub async fn led_task(
    mut led: Ws2812<'static, TIM2, GPDMA1_CH1, Irqs, { ws2812::buf_len(1) }>,
) -> ! {
    loop {
        let color = LED_SIGNAL.wait().await;
        led.write(&[color]).await;
    }
}
