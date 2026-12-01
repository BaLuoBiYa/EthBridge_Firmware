//! EtherCAT 从站协议与标准 ESC 抽象层（与底层物理芯片解耦）

#![allow(dead_code)]

pub mod esc;
pub mod regs;

#[allow(unused_imports)]
pub use esc::{EscBus, EscReg};
#[allow(unused_imports)]
pub use regs::{AlControl, AlState, SyncManager};
