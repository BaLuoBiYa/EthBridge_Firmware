//! 板级硬件初始化模块 (MCU: STM32H563RGT6, 参考: PCB.ioc)

use cortex_m::singleton;
use embassy_stm32::can::{self, CanConfigurator};
use embassy_stm32::dma;
use embassy_stm32::eth::{self, Ethernet, GenericPhy, PacketQueue, Sma};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, OutputType, Pull, Speed};
use embassy_stm32::i2c::{self, I2c, Master};
use embassy_stm32::i2s::{self, I2S};
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::ospi::{self, Ospi};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale, mux,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{Config, bind_interrupts, interrupt, peripherals};

const DEFAULT_MAC_ADDR: [u8; 6] = [0x02, 0x00, 0x00, 0x00, 0x00, 0x01];

pub type EthDevice = Ethernet<'static, peripherals::ETH, GenericPhy<Sma<'static, peripherals::ETH_SMA>>>;

// 绑定中断
bind_interrupts!(struct Irqs {
    EXTI13 => exti::InterruptHandler<interrupt::typelevel::EXTI13>;
    EXTI14 => exti::InterruptHandler<interrupt::typelevel::EXTI14>;
    ETH => eth::InterruptHandler;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    FDCAN2_IT0 => can::IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => can::IT1InterruptHandler<peripherals::FDCAN2>;
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
});

/// 板级外设与引脚集合，所有驱动均持有 `'static` 生命周期，便于直接拆分移交至各异步任务。
#[allow(dead_code)]
pub struct Board {
    // GPIO 输出
    pub en_amp: Output<'static>,
    pub esp_en: Output<'static>,
    pub en_pc: Output<'static>,
    pub sw_nrst: Output<'static>,
    pub cat_nrst: Output<'static>,

    // 外部中断输入 (EXTI)
    pub sw_int: ExtiInput<'static, Async>,
    pub cat_irq: ExtiInput<'static, Async>,

    // 通信与外设驱动
    pub eth: EthDevice,
    pub fdcan1: CanConfigurator<'static>,
    pub fdcan2: CanConfigurator<'static>,
    pub usart1: Uart<'static, Blocking>,
    pub usart6: Uart<'static, Blocking>,
    pub uart4: Uart<'static, Blocking>,
    pub uart5: Uart<'static, Blocking>,
    pub uart7: Uart<'static, Blocking>,
    pub i2c3: I2c<'static, Blocking, Master>,
    pub octospi1: Ospi<'static, peripherals::OCTOSPI1, Blocking>,
    pub i2s2: I2S<'static, u16>,
    pub ws2812_pwm: SimplePwm<'static, peripherals::TIM2>,
}

/// 初始化板级时钟树与全部外设。
pub fn init() -> Board {
    let p = embassy_stm32::init(clock_config());

    let eth_queue = singleton!(: PacketQueue<4, 4> = PacketQueue::new()).unwrap();
    let i2s_buf = singleton!(: [u16; 256] = [0u16; 256]).unwrap();

    let mut fdcan1 = CanConfigurator::new(p.FDCAN1, p.PB8, p.PB7, Irqs);
    fdcan1.set_bitrate(520_833);

    let mut fdcan2 = CanConfigurator::new(p.FDCAN2, p.PB5, p.PB6, Irqs);
    fdcan2.set_bitrate(520_833);

    let mut i2s2_config = i2s::Config::default();
    i2s2_config.frequency = Hertz(8_000);
    i2s2_config.master_clock = false;

    let ws2812_ch1 = PwmPin::new(p.PA0, OutputType::PushPull);

    Board {
        en_amp: Output::new(p.PA3, Level::Low, Speed::Low),
        esp_en: Output::new(p.PA15, Level::Low, Speed::Low),
        en_pc: Output::new(p.PB13, Level::Low, Speed::Low),
        sw_nrst: Output::new(p.PC8, Level::Low, Speed::Low),
        cat_nrst: Output::new(p.PC14, Level::Low, Speed::Low),

        sw_int: ExtiInput::new(p.PB14, p.EXTI14, Pull::None, Irqs),
        cat_irq: ExtiInput::new(p.PC13, p.EXTI13, Pull::None, Irqs),

        eth: Ethernet::new(
            eth_queue,
            p.ETH,
            Irqs,
            p.PA1,  // ETH_RMII_REF_CLK
            p.PA7,  // ETH_RMII_CRS_DV
            p.PC4,  // ETH_RMII_RXD0
            p.PC5,  // ETH_RMII_RXD1
            p.PB12, // ETH_RMII_TXD0
            p.PB15, // ETH_RMII_TXD1
            p.PA5,  // ETH_RMII_TX_EN
            DEFAULT_MAC_ADDR,
            p.ETH_SMA,
            p.PA2, // ETH_MDIO
            p.PC1, // ETH_MDC
        ),

        fdcan1,
        fdcan2,

        usart1: Uart::new_blocking(p.USART1, p.PA10, p.PA9, usart::Config::default()).unwrap(),
        usart6: Uart::new_blocking(p.USART6, p.PC7, p.PC6, usart::Config::default()).unwrap(),
        uart4: Uart::new_blocking(p.UART4, p.PC11, p.PC10, usart::Config::default()).unwrap(),
        uart5: Uart::new_blocking(p.UART5, p.PD2, p.PC12, usart::Config::default()).unwrap(),
        uart7: Uart::new_blocking(p.UART7, p.PB3, p.PB4, usart::Config::default()).unwrap(),

        i2c3: I2c::new_blocking(p.I2C3, p.PA8, p.PC9, i2c::Config::default()),

        octospi1: Ospi::new_blocking_quadspi(
            p.OCTOSPI1,
            p.PB2,  // OCTOSPI1_CLK
            p.PB1,  // OCTOSPI1_IO0
            p.PB0,  // OCTOSPI1_IO1
            p.PC2,  // OCTOSPI1_IO2
            p.PA6,  // OCTOSPI1_IO3
            p.PB10, // OCTOSPI1_NCS
            ospi::Config::default(),
        ),

        i2s2: I2S::new_txonly_nomck(
            p.SPI2,
            p.PC3,
            p.PA11,
            p.PA12,
            p.GPDMA1_CH0,
            i2s_buf,
            Irqs,
            i2s2_config,
        ),

        ws2812_pwm: SimplePwm::new(
            p.TIM2,
            Some(ws2812_ch1),
            None,
            None,
            None,
            Hertz::khz(800),
            CountingMode::EdgeAlignedUp,
        ),
    }
}

fn clock_config() -> Config {
    let mut config = Config::default();

    // HSE = 25 MHz (PH0-OSC_IN, PH1-OSC_OUT)
    config.rcc.hse = Some(Hse {
        freq: Hertz(25_000_000),
        mode: HseMode::Oscillator,
    });

    // PLL1: 25 MHz / 2 * 40 = 500 MHz VCO -> PLL1P = 250 MHz (SYSCLK), PLL1Q = 166.67 MHz
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,
        mul: PllMul::MUL40,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV3),
        divr: None,
    });

    // PLL2: 25 MHz / 25 * 250 = 250 MHz VCO -> PLL2P = 125 MHz (I2S2/SPI2)
    config.rcc.pll2 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV25,
        mul: PllMul::MUL250,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV2),
        divr: Some(PllDiv::DIV2),
    });

    // 总线时钟: SYSCLK = HCLK = APB1 = APB2 = APB3 = 250 MHz
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV1;
    config.rcc.apb2_pre = APBPrescaler::DIV1;
    config.rcc.apb3_pre = APBPrescaler::DIV1;

    // 外设内核时钟多路复用 (Mux)
    config.rcc.mux.fdcan12sel = mux::Fdcansel::HSE; // 25 MHz
    config.rcc.mux.spi2sel = mux::Spi2sel::PLL2_P; // 125 MHz (I2S2)
    config.rcc.mux.octospi1sel = mux::Octospisel::HCLK4; // 250 MHz
    config.rcc.mux.i2c3sel = mux::I2c34sel::PCLK3; // 250 MHz
    config.rcc.mux.usart1sel = mux::Usart1sel::PCLK2; // 250 MHz
    config.rcc.mux.usart6sel = mux::Usartsel::PCLK1; // 250 MHz
    config.rcc.mux.uart4sel = mux::Usartsel::PCLK1; // 250 MHz
    config.rcc.mux.uart5sel = mux::Usartsel::PCLK1; // 250 MHz
    config.rcc.mux.uart7sel = mux::Usartsel::PCLK1; // 250 MHz

    config
}
