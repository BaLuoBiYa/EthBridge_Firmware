//! LAN9252 OCTOSPI1 (4 线 SQI) 自检任务

use defmt::{error, info};
use embassy_stm32::{gpio::Output, mode::Blocking, ospi::Ospi, peripherals::OCTOSPI1};

use crate::{
    driver::lan9252::{Error, Lan9252},
    ethercat::{EscBus, regs as esc},
};

#[embassy_executor::task]
pub async fn task(octospi1: Ospi<'static, OCTOSPI1, Blocking>, cat_nrst: Output<'static>) {
    let mut lan9252 = Lan9252::new(octospi1, cat_nrst);
    if let Err(e) = self_test(&mut lan9252).await {
        error!("LAN9252 self-test failed: {:?}", e);
    }
}

async fn self_test(lan9252: &mut Lan9252<'_>) -> Result<(), Error> {
    let _ = lan9252.probe().await?;

    // 1. 校验 ESC 间接寄存器读写 (AL_EVENT_MASK 0x0204)
    let test_mask = esc::AL_EVENT_AL_CONTROL | esc::al_event_sm(0) | esc::al_event_sm(2);
    lan9252.write_al_event_mask(test_mask)?;
    let read_mask = lan9252.read_al_event_mask()?;
    lan9252.write_al_event_mask(0)?;
    if read_mask != test_mask {
        error!(
            "LAN9252 ESC CSR mismatch: wrote={:#010x} read={:#010x}",
            test_mask, read_mask
        );
        return Err(Error::ByteTestFailed(read_mask));
    }

    // 2. 校验 PRAM FIFO 读写（含非 4 字节对齐首尾及跨 64B FIFO 深度分块）
    let mut tx = [0u8; 70];
    for (i, b) in tx.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(37).wrapping_add(0x5A);
    }
    let mut rx = [0u8; 70];
    lan9252.write_pram(0x1001, &tx)?;
    lan9252.read_pram(0x1001, &mut rx)?;
    if tx != rx {
        error!("LAN9252 PRAM loopback mismatch");
        return Err(Error::ByteTestFailed(0));
    }

    let dl_status = lan9252.read_dl_status()?;
    let al_status = lan9252.read_al_status()?;
    info!(
        "LAN9252 ESC CSR & PRAM OK: dl_status={:#06x} al_status={:#06x}",
        dl_status, al_status
    );
    Ok(())
}
