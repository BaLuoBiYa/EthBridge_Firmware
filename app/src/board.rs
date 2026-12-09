//! 板级硬件初始化模块 (MCU: STM32H563RGT6, 参考: PCB.ioc)

use cortex_m::singleton;
use embassy_stm32::{
    Config, Peri, bind_interrupts,
    can::{self, CanConfigurator},
    dma,
    eth::{self, Ethernet, GenericPhy, PacketQueue, Sma},
    exti::{self, ExtiInput},
    gpio::{Level, Output, OutputType, Pull, Speed},
    i2s::{self, I2S},
    interrupt,
    mode::{Async, Blocking},
    ospi::{self, Ospi},
    pac,
    peripherals,
    rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource,
        Sysclk, VoltageScale, mux,
    },
    time::Hertz,
    timer::{
        low_level::CountingMode,
        simple_pwm::{PwmPin, SimplePwm},
    },
    uid,
    usart::{self, Uart},
};
use embassy_time::{Duration, block_for};

/// 基于芯片唯一 96-bit UID 生成确定性的本地管理单播 MAC 地址 (`02:xx:xx:xx:xx:xx`)
pub fn unique_mac_addr() -> [u8; 6] {
    const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const FNV_PRIME: u64 = 0x0100_0000_01b3;

    let mut hash = FNV_OFFSET;
    for b in uid::uid() {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    let h = hash.to_le_bytes();
    let mut mac = [0x02, h[0], h[1], h[2], h[3], h[4]];
    if (mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) == 0 {
        mac[5] = 0x01;
    }
    mac
}

pub type EthDevice =
    Ethernet<'static, peripherals::ETH, GenericPhy<Sma<'static, peripherals::ETH_SMA>>>;

/// FDCAN 硬件资源句柄（支持运行期按需重建 `CanConfigurator` 完成热重配与 Bus-Off 恢复）
pub struct CanHw<
    T: embassy_stm32::PeripheralType + 'static,
    RX: embassy_stm32::PeripheralType + 'static,
    TX: embassy_stm32::PeripheralType + 'static,
> {
    pub peri: Peri<'static, T>,
    pub rx: Peri<'static, RX>,
    pub tx: Peri<'static, TX>,
}

impl<
    T: embassy_stm32::PeripheralType + 'static,
    RX: embassy_stm32::PeripheralType + 'static,
    TX: embassy_stm32::PeripheralType + 'static,
> CanHw<T, RX, TX>
where
    T: can::Instance,
    RX: can::RxPin<T>,
    TX: can::TxPin<T>,
    Irqs: interrupt::typelevel::Binding<T::IT0Interrupt, can::IT0InterruptHandler<T>>
        + interrupt::typelevel::Binding<T::IT1Interrupt, can::IT1InterruptHandler<T>>,
{
    #[allow(dead_code)]
    pub fn make_configurator(&mut self) -> CanConfigurator<'_> {
        CanConfigurator::new(
            self.peri.reborrow(),
            self.rx.reborrow(),
            self.tx.reborrow(),
            Irqs,
        )
    }

    #[allow(dead_code)]
    pub fn into_configurator(self) -> CanConfigurator<'static> {
        CanConfigurator::new(self.peri, self.rx, self.tx, Irqs)
    }
}

pub type Fdcan1Hw = CanHw<peripherals::FDCAN1, peripherals::PB8, peripherals::PB7>;
pub type Fdcan2Hw = CanHw<peripherals::FDCAN2, peripherals::PB5, peripherals::PB6>;

// 绑定中断 (包含 EXTI、ETH、FDCAN、USART/UART 及各 GPDMA 通道)
bind_interrupts!(pub struct Irqs {
    EXTI13 => exti::InterruptHandler<interrupt::typelevel::EXTI13>;
    ETH => eth::InterruptHandler;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    FDCAN2_IT0 => can::IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => can::IT1InterruptHandler<peripherals::FDCAN2>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    USART6 => usart::InterruptHandler<peripherals::USART6>;
    UART4 => usart::InterruptHandler<peripherals::UART4>;
    UART5 => usart::InterruptHandler<peripherals::UART5>;
    GPDMA1_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA1_CH0>;
    GPDMA1_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA1_CH1>;
    GPDMA1_CHANNEL3 => dma::InterruptHandler<peripherals::GPDMA1_CH3>;
    GPDMA1_CHANNEL4 => dma::InterruptHandler<peripherals::GPDMA1_CH4>;
    GPDMA1_CHANNEL5 => dma::InterruptHandler<peripherals::GPDMA1_CH5>;
    GPDMA1_CHANNEL6 => dma::InterruptHandler<peripherals::GPDMA1_CH6>;
    GPDMA1_CHANNEL7 => dma::InterruptHandler<peripherals::GPDMA1_CH7>;
    GPDMA2_CHANNEL0 => dma::InterruptHandler<peripherals::GPDMA2_CH0>;
    GPDMA2_CHANNEL1 => dma::InterruptHandler<peripherals::GPDMA2_CH1>;
    GPDMA2_CHANNEL2 => dma::InterruptHandler<peripherals::GPDMA2_CH2>;
});

/// 板级外设与引脚集合，所有驱动均持有 `'static` 生命周期，便于直接拆分移交至各异步任务。
#[allow(dead_code)]
pub struct Board {
    // GPIO 输出
    pub en_amp: Output<'static>,
    pub en_pc: Output<'static>,
    pub sw_nrst: Output<'static>,
    pub cat_nrst: Output<'static>,

    // 外部中断输入 (EXTI)
    pub cat_irq: ExtiInput<'static, Async>,

    // 通信与外设驱动 (均已启用异步 DMA / 中断驱动)
    pub eth: EthDevice,
    pub fdcan1: Fdcan1Hw,
    pub fdcan2: Fdcan2Hw,
    pub usart1: Uart<'static, Async>,
    pub usart6: Uart<'static, Async>,
    pub uart4: Uart<'static, Async>,
    pub uart5: Uart<'static, Async>,
    pub octospi1: Ospi<'static, peripherals::OCTOSPI1, Blocking>,
    pub i2s2: I2S<'static, u16>,
    pub ws2812_pwm: SimplePwm<'static, peripherals::TIM2>,
    pub ws2812_dma: Peri<'static, peripherals::GPDMA1_CH1>,
}

/// 刷新硬件独立看门狗 IWDG 计数器（未启动 IWDG 时为空操作）
#[inline]
pub fn feed_iwdg() {
    pac::IWDG
        .kr()
        .write(|w| w.set_key(pac::iwdg::vals::Key::RESET));
}

/// 配置 Cortex-M33 MPU，将 STM32H5 只读/UID/OTP 区域 (`0x08FFF800..=0x08FFFFFF`) 设为不可缓存。
///
/// 启用 ICACHE 后，默认内存映射会将整个 AHB Flash 地址空间视为可缓存，而 STM32H5 的
/// 只读系统参数区 (UID/OTP/校准数据) 在硬件上不支持缓存访问，直接读取会触发精确 BusFault。
fn configure_mpu_ro_noncacheable() {
    use cortex_m::asm::{dsb, isb};
    use cortex_m::peripheral::MPU;

    // SAFETY: 在 init() 早期单线程上下文调用，仅配置 Region 0 覆盖只读系统参数区并保留 PRIVDEFENA。
    unsafe {
        let mpu = &*MPU::PTR;
        dsb();
        // 先禁用 MPU
        mpu.ctrl.write(0);
        // Attr0 = 0x44: Normal memory, Outer Non-cacheable (0b0100), Inner Non-cacheable (0b0100)
        let mair0 = (mpu.mair[0].read() & !0xFF) | 0x44;
        mpu.mair[0].write(mair0);
        // Region 0: 0x08FFF800..=0x08FFFFFF, All-RO (AP=0b11), Execute-Never (XN=1), Non-shareable
        mpu.rnr.write(0);
        mpu.rbar.write(0x08FF_F800 | (0b11 << 1) | 1);
        // RLAR: Limit 0x08FFFFE0 (覆盖至 0x08FFFFFF), AttrIndx=0, EN=1
        mpu.rlar.write(0x08FF_FFE0 | 1);
        // ENABLE (bit 0) | PRIVDEFENA (bit 2): 未命中 Region 0 的特权访问沿用默认内存映射
        mpu.ctrl.write((1 << 2) | (1 << 0));
        dsb();
        isb();
    }
}

/// 启用 STM32H5 的 AHB 指令缓存 (ICACHE)，加速内部 Flash 取指。
fn enable_icache() {
    while pac::ICACHE.sr().read().busyf() {}
    pac::ICACHE.cr().modify(|w| w.set_cacheinv(true));
    while pac::ICACHE.sr().read().busyf() {}
    pac::ICACHE.cr().modify(|w| w.set_en(true));
}

/// 初始化板级时钟树与全部外设。
pub fn init() -> Board {
    let p = embassy_stm32::init(clock_config());
    configure_mpu_ro_noncacheable();
    enable_icache();

    let eth_queue = singleton!(: PacketQueue<8, 8> = PacketQueue::new()).unwrap();
    let i2s_buf = singleton!(: [u16; 256] = [0u16; 256]).unwrap();

    let fdcan1 = Fdcan1Hw {
        peri: p.FDCAN1,
        rx: p.PB8,
        tx: p.PB7,
    };

    let fdcan2 = Fdcan2Hw {
        peri: p.FDCAN2,
        rx: p.PB5,
        tx: p.PB6,
    };

    let mut i2s2_config = i2s::Config::default();
    i2s2_config.frequency = Hertz(8_000);
    i2s2_config.master_clock = false;

    let ws2812_ch1 = PwmPin::new(p.PA0, OutputType::PushPull);

    // 初始化 PHY 之前先通过 SW_NRST (PC8) 完成硬件复位并释放，确保 MDIO 可响应
    let mut sw_nrst = Output::new(p.PC8, Level::Low, Speed::Low);
    block_for(Duration::from_millis(10));
    sw_nrst.set_high();
    block_for(Duration::from_millis(20));

    let eth = Ethernet::new(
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
        unique_mac_addr(),
        p.ETH_SMA,
        p.PA2, // ETH_MDIO
        p.PC1, // ETH_MDC
    );

    Board {
        en_amp: Output::new(p.PA3, Level::Low, Speed::Low),
        en_pc: Output::new(p.PB13, Level::Low, Speed::Low),
        sw_nrst,
        cat_nrst: Output::new(p.PC14, Level::Low, Speed::Low),

        cat_irq: ExtiInput::new(p.PC13, p.EXTI13, Pull::None, Irqs),

        eth,

        fdcan1,
        fdcan2,

        usart1: Uart::new(
            p.USART1,
            p.PA10,
            p.PA9,
            p.GPDMA1_CH3,
            p.GPDMA1_CH4,
            Irqs,
            usart::Config::default(),
        )
        .unwrap(),
        usart6: Uart::new(
            p.USART6,
            p.PC7,
            p.PC6,
            p.GPDMA1_CH5,
            p.GPDMA1_CH6,
            Irqs,
            usart::Config::default(),
        )
        .unwrap(),
        uart4: Uart::new(
            p.UART4,
            p.PC11,
            p.PC10,
            p.GPDMA1_CH7,
            p.GPDMA2_CH0,
            Irqs,
            usart::Config::default(),
        )
        .unwrap(),
        uart5: Uart::new(
            p.UART5,
            p.PD2,
            p.PC12,
            p.GPDMA2_CH1,
            p.GPDMA2_CH2,
            Irqs,
            usart::Config::default(),
        )
        .unwrap(),

        octospi1: {
            let mut ospi_config = ospi::Config::default();
            ospi_config.device_size = ospi::MemorySize::_64KiB;
            ospi_config.clock_prescaler = 9; // 250 MHz / (9 + 1) = 25 MHz
            ospi_config.sample_shifting = true;
            ospi_config.fifo_threshold = ospi::FIFOThresholdLevel::_4Bytes;
            Ospi::new_blocking_quadspi(
                p.OCTOSPI1,
                p.PB2,  // OCTOSPI1_CLK
                p.PB1,  // OCTOSPI1_IO0
                p.PB0,  // OCTOSPI1_IO1
                p.PC2,  // OCTOSPI1_IO2
                p.PA6,  // OCTOSPI1_IO3
                p.PB10, // OCTOSPI1_NCS
                ospi_config,
            )
        },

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
        ws2812_dma: p.GPDMA1_CH1,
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
    config.rcc.mux.usart1sel = mux::Usart1sel::PCLK2; // 250 MHz
    config.rcc.mux.usart6sel = mux::Usartsel::PCLK1; // 250 MHz
    config.rcc.mux.uart4sel = mux::Usartsel::PCLK1; // 250 MHz
    config.rcc.mux.uart5sel = mux::Usartsel::PCLK1; // 250 MHz

    config
}
