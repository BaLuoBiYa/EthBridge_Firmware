//! 硬件自检与性能压测统一入口（由 Cargo feature 控制，默认全部关闭）

#[cfg(feature = "can-test")]
pub mod can;
#[cfg(feature = "lan9252-test")]
pub mod lan9252;
#[cfg(feature = "net-bench")]
pub mod net_bench;
#[cfg(feature = "rs485-test")]
pub mod rs485;

pub const STACK_RESOURCES: usize = if cfg!(feature = "net-bench") { 6 } else { 4 };

#[cfg(any(
    feature = "net-bench",
    feature = "rs485-test",
    feature = "can-test",
    feature = "lan9252-test"
))]
#[embassy_executor::task]
pub async fn test_task(
    #[cfg(feature = "net-bench")] spawner: embassy_executor::Spawner,
    #[cfg(feature = "net-bench")] stack: embassy_net::Stack<'static>,
    #[cfg(feature = "rs485-test")] usart1: embassy_stm32::usart::Uart<'static, embassy_stm32::mode::Async>,
    #[cfg(feature = "rs485-test")] usart6: embassy_stm32::usart::Uart<'static, embassy_stm32::mode::Async>,
    #[cfg(feature = "rs485-test")] uart4: embassy_stm32::usart::Uart<'static, embassy_stm32::mode::Async>,
    #[cfg(feature = "rs485-test")] uart5: embassy_stm32::usart::Uart<'static, embassy_stm32::mode::Async>,
    #[cfg(feature = "can-test")] fdcan1: embassy_stm32::can::CanConfigurator<'static>,
    #[cfg(feature = "can-test")] fdcan2: embassy_stm32::can::CanConfigurator<'static>,
    #[cfg(feature = "lan9252-test")] octospi1: embassy_stm32::ospi::Ospi<
        'static,
        embassy_stm32::peripherals::OCTOSPI1,
        embassy_stm32::mode::Blocking,
    >,
    #[cfg(feature = "lan9252-test")] cat_nrst: embassy_stm32::gpio::Output<'static>,
) {
    #[cfg(feature = "net-bench")]
    {
        spawner.spawn(net_bench::udp_echo_task(stack).unwrap());
        spawner.spawn(net_bench::tcp_rx_sink_task(stack).unwrap());
        spawner.spawn(net_bench::tcp_tx_source_task(stack).unwrap());
    }

    #[cfg(feature = "lan9252-test")]
    lan9252::run(octospi1, cat_nrst).await;

    #[cfg(feature = "rs485-test")]
    rs485::run(usart1, usart6, uart4, uart5).await;

    #[cfg(feature = "can-test")]
    can::run(fdcan1, fdcan2).await;
}

/// 在 `main` 中以单行方式启动已启用的测试任务，未启用任何测试 feature 时不占用任何外设与代码。
macro_rules! spawn_tests {
    ($spawner:expr, $stack:expr, $board:expr) => {
        #[cfg(any(
            feature = "net-bench",
            feature = "rs485-test",
            feature = "can-test",
            feature = "lan9252-test"
        ))]
        $spawner
            .spawn(
                crate::test::test_task(
                    #[cfg(feature = "net-bench")]
                    $spawner,
                    #[cfg(feature = "net-bench")]
                    $stack,
                    #[cfg(feature = "rs485-test")]
                    $board.usart1,
                    #[cfg(feature = "rs485-test")]
                    $board.usart6,
                    #[cfg(feature = "rs485-test")]
                    $board.uart4,
                    #[cfg(feature = "rs485-test")]
                    $board.uart5,
                    #[cfg(feature = "can-test")]
                    $board.fdcan1,
                    #[cfg(feature = "can-test")]
                    $board.fdcan2,
                    #[cfg(feature = "lan9252-test")]
                    $board.octospi1,
                    #[cfg(feature = "lan9252-test")]
                    $board.cat_nrst,
                )
                .unwrap(),
            );
    };
}

pub(crate) use spawn_tests;
