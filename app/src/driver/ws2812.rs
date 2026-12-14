//! WS2812B RGB LED 驱动 (基于通用定时器 PWM + GPDMA)

use embassy_stm32::{
    Peri,
    dma::InterruptHandler,
    interrupt::typelevel::Binding,
    timer::{Channel, GeneralInstance4Channel, UpDma, simple_pwm::SimplePwm},
};

/// 复位低电平持续时间对应的 800 kHz 周期数 (64 * 1.25 us = 80 us > 50 us)
pub const RESET_SLOTS: usize = 64;

/// 计算驱动 `num_leds` 颗 WS2812 所需的 DMA 缓冲区长度
pub const fn buf_len(num_leds: usize) -> usize {
    num_leds * 24 + RESET_SLOTS
}

/// RGB 颜色值
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const BLACK: Self = Self::new(0, 0, 0);
    pub const RED: Self = Self::new(255, 0, 0);
    pub const GREEN: Self = Self::new(0, 255, 0);
    pub const BLUE: Self = Self::new(0, 0, 255);
    pub const YELLOW: Self = Self::new(255, 160, 0);
    pub const CYAN: Self = Self::new(0, 255, 255);
    pub const WHITE: Self = Self::new(255, 255, 255);

    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    /// 按百分比 (`0..=100`) 缩放 RGB 亮度
    pub const fn scale(self, brightness: u8) -> Self {
        let p = if brightness > 100 { 100 } else { brightness } as u16;
        Self {
            r: (self.r as u16 * p / 100) as u8,
            g: (self.g as u16 * p / 100) as u8,
            b: (self.b as u16 * p / 100) as u8,
        }
    }
}

/// WS2812B 异步驱动，使用 `BUF_LEN = ws2812::buf_len(LED数量)` 静态分配波形缓冲
pub struct Ws2812<'d, T, D, I, const BUF_LEN: usize>
where
    T: GeneralInstance4Channel,
    D: UpDma<T>,
{
    pwm: SimplePwm<'d, T>,
    channel: Channel,
    dma: Peri<'d, D>,
    irq: I,
    t0h: u16,
    t1h: u16,
    brightness: u8,
    buf: [u16; BUF_LEN],
}

impl<'d, T, D, I, const BUF_LEN: usize> Ws2812<'d, T, D, I, BUF_LEN>
where
    T: GeneralInstance4Channel,
    D: UpDma<T>,
    I: Binding<D::Interrupt, InterruptHandler<D>> + Copy,
    u16: Into<T::Word>,
{
    /// 创建 WS2812 驱动实例（需保证 `pwm` 已配置为 800 kHz，且 `channel` 已绑定对应引脚）
    pub fn new(pwm: SimplePwm<'d, T>, channel: Channel, dma: Peri<'d, D>, irq: I) -> Self {
        let max_duty = pwm.max_duty_cycle();
        // WS2812B 800 kHz (1.25 us): T0H ≈ 0.40 us (32%), T1H ≈ 0.80 us (64%)
        let t0h = (max_duty * 32 / 100) as u16;
        let t1h = (max_duty * 64 / 100) as u16;

        Self {
            pwm,
            channel,
            dma,
            irq,
            t0h,
            t1h,
            brightness: 100,
            buf: [0; BUF_LEN],
        }
    }

    /// 设置全局亮度百分比 (`0..=100`)
    pub fn set_brightness(&mut self, percent: u8) {
        self.brightness = percent.min(100);
    }

    /// 获取当前全局亮度百分比 (`0..=100`)
    pub fn brightness(&self) -> u8 {
        self.brightness
    }

    /// 写入一组 LED 颜色并异步等待 DMA 发送完成（含末尾复位信号）
    pub async fn write(&mut self, colors: &[Rgb]) {
        let max_leds = BUF_LEN.saturating_sub(RESET_SLOTS) / 24;
        let count = colors.len().min(max_leds);

        for (led_idx, color) in colors[..count].iter().enumerate() {
            let scaled = color.scale(self.brightness);
            // WS2812 字节序为 GRB，每字节 MSB 先发
            let grb = [scaled.g, scaled.r, scaled.b];
            let base = led_idx * 24;
            for (byte_idx, &byte) in grb.iter().enumerate() {
                for bit_idx in 0..8 {
                    let is_one = (byte & (1 << (7 - bit_idx))) != 0;
                    self.buf[base + byte_idx * 8 + bit_idx] =
                        if is_one { self.t1h } else { self.t0h };
                }
            }
        }

        // 未覆盖区域及末尾 RESET_SLOTS 全部保持 0（低电平）
        let used_bits = count * 24;
        self.buf[used_bits..].fill(0);

        self.pwm
            .waveform_up(self.dma.reborrow(), self.irq, self.channel, &self.buf)
            .await;
    }
}
