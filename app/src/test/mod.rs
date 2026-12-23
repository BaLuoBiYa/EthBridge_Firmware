//! 硬件自检与性能压测模块（由 Cargo feature 控制，默认全部关闭）

#[cfg(feature = "can-test")]
pub mod can;
#[cfg(feature = "lan9252-test")]
pub mod lan9252;
#[cfg(feature = "net-bench")]
pub mod net_bench;
#[cfg(feature = "rs485-test")]
pub mod rs485;
