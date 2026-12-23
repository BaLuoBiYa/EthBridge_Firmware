//! STM32H563RGT6 最小 A/B 可回退 Bootloader 共享元数据、镜像头与状态机库

#![cfg_attr(not(test), no_std)]

pub mod crc32;
#[cfg(feature = "h5-flash")]
pub mod h5_flash;
pub mod image;
pub mod layout;
pub mod meta;

#[cfg(test)]
mod tests {
    use crate::crc32::ieee_crc32;
    use crate::image::{ImageHeader, validate_slot_image};
    use crate::layout::{
        APP_SLOT_OFFSET, APP_VECTOR_ADDR, BANK_SIZE, FLASH_BASE, FLASH_WRITE_SIZE,
        HEADER_AREA_SIZE, INACTIVE_BANK_BASE, META_OFFSET, META_SECTOR_SIZE, PhysBank, SRAM_END,
    };
    use crate::meta::{
        BootAction, BootFlash, FlashError, META_RECORD_SIZE, SlotState, confirm_boot, decide_boot,
        load_meta, stage_ota,
    };

    /// 模拟 STM32H5 双物理 Bank Flash（含 `SWAP_BANK` 重映射、16B 不可覆写 ECC 约束与故障注入）
    struct MockDualBankFlash {
        swapped: bool,
        meta: [[u8; META_SECTOR_SIZE as usize]; 2],
        meta_ecc_poison: [bool; 2],
        slots: [Vec<u8>; 2],
        slot_ecc_poison: [bool; 2],
        write_ops: usize,
        erase_ops: usize,
    }

    impl MockDualBankFlash {
        fn new() -> Self {
            Self {
                swapped: false,
                meta: [[0xFF; META_SECTOR_SIZE as usize]; 2],
                meta_ecc_poison: [false; 2],
                slots: [vec![0xFF; 64 * 1024], vec![0xFF; 64 * 1024]],
                slot_ecc_poison: [false; 2],
                write_ops: 0,
                erase_ops: 0,
            }
        }

        fn install_valid_image(&mut self, bank: PhysBank, payload_seed: u8) {
            let mut payload = vec![payload_seed; 1024];
            let msp = SRAM_END;
            let reset_handler = (APP_VECTOR_ADDR + 0x240) | 1;
            payload[0..4].copy_from_slice(&msp.to_le_bytes());
            payload[4..8].copy_from_slice(&reset_handler.to_le_bytes());

            let crc = ieee_crc32(&payload);
            let hdr = ImageHeader::new(payload.len() as u32, crc);

            let slot = &mut self.slots[bank as usize];
            slot.fill(0xFF);
            slot[0..16].copy_from_slice(&hdr.to_bytes());
            let start = HEADER_AREA_SIZE as usize;
            slot[start..start + payload.len()].copy_from_slice(&payload);
            self.slot_ecc_poison[bank as usize] = false;
        }

        fn corrupt_slot_payload(&mut self, bank: PhysBank) {
            let start = HEADER_AREA_SIZE as usize;
            self.slots[bank as usize][start + 64] ^= 0x55;
        }

        fn map_addr(&self, cpu_addr: u32) -> (PhysBank, u32) {
            if (FLASH_BASE..INACTIVE_BANK_BASE).contains(&cpu_addr) {
                (PhysBank::active(self.swapped), cpu_addr - FLASH_BASE)
            } else {
                assert!((INACTIVE_BANK_BASE..INACTIVE_BANK_BASE + BANK_SIZE).contains(&cpu_addr));
                (
                    PhysBank::inactive(self.swapped),
                    cpu_addr - INACTIVE_BANK_BASE,
                )
            }
        }

        fn apply_swap(&mut self, target_bank: PhysBank) {
            self.swapped = target_bank.requires_swap();
        }
    }

    impl BootFlash for MockDualBankFlash {
        fn swapped(&self) -> bool {
            self.swapped
        }

        fn read_checked(&self, cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError> {
            let (bank, off) = self.map_addr(cpu_addr);
            if (META_OFFSET..META_OFFSET + META_SECTOR_SIZE).contains(&off) {
                if self.meta_ecc_poison[bank as usize] {
                    return Err(FlashError::Ecc);
                }
                let rel = (off - META_OFFSET) as usize;
                buf.copy_from_slice(&self.meta[bank as usize][rel..rel + buf.len()]);
                return Ok(());
            }
            if off >= APP_SLOT_OFFSET {
                if self.slot_ecc_poison[bank as usize] {
                    return Err(FlashError::Ecc);
                }
                let rel = (off - APP_SLOT_OFFSET) as usize;
                buf.copy_from_slice(&self.slots[bank as usize][rel..rel + buf.len()]);
                return Ok(());
            }
            Err(FlashError::Program)
        }

        fn write_quadword(
            &mut self,
            cpu_addr: u32,
            data: &[u8; FLASH_WRITE_SIZE],
        ) -> Result<(), FlashError> {
            let (bank, off) = self.map_addr(cpu_addr);
            assert!((META_OFFSET..META_OFFSET + META_SECTOR_SIZE).contains(&off));
            let rel = (off - META_OFFSET) as usize;
            let dst = &mut self.meta[bank as usize][rel..rel + META_RECORD_SIZE];
            if !dst.iter().all(|&b| b == 0xFF) {
                return Err(FlashError::Ecc);
            }
            dst.copy_from_slice(data);
            self.write_ops += 1;
            Ok(())
        }

        fn erase_meta_sector(&mut self, bank: PhysBank) -> Result<(), FlashError> {
            self.meta[bank as usize].fill(0xFF);
            self.meta_ecc_poison[bank as usize] = false;
            self.erase_ops += 1;
            Ok(())
        }
    }

    #[test]
    fn crc32_matches_standard_vector() {
        assert_eq!(ieee_crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn phys_to_cpu_mapping_tracks_swap_bank() {
        assert_eq!(PhysBank::Bank1.cpu_addr(META_OFFSET, false), 0x0800_4000);
        assert_eq!(PhysBank::Bank2.cpu_addr(META_OFFSET, false), 0x0808_4000);
        assert_eq!(PhysBank::Bank1.cpu_addr(META_OFFSET, true), 0x0808_4000);
        assert_eq!(PhysBank::Bank2.cpu_addr(META_OFFSET, true), 0x0800_4000);
    }

    #[test]
    fn factory_blank_boot_and_fallback_to_bank2() {
        let mut flash = MockDualBankFlash::new();
        assert_eq!(decide_boot(&mut flash), BootAction::WaitProgram);

        flash.install_valid_image(PhysBank::Bank2, 0xAA);
        assert_eq!(
            decide_boot(&mut flash),
            BootAction::SwapBankAndReset {
                target_bank: PhysBank::Bank2
            }
        );

        flash.apply_swap(PhysBank::Bank2);
        assert!(matches!(
            decide_boot(&mut flash),
            BootAction::JumpActive {
                is_trial: false,
                ..
            }
        ));
        assert_eq!(flash.write_ops, 0);
        assert_eq!(flash.erase_ops, 0);
    }

    #[test]
    fn ota_trial_exhaustion_rolls_back_to_bank1() {
        let mut flash = MockDualBankFlash::new();
        flash.install_valid_image(PhysBank::Bank1, 0x11);
        confirm_boot(&mut flash).unwrap();

        flash.install_valid_image(PhysBank::Bank2, 0x22);
        stage_ota(&mut flash, 3).unwrap();

        assert_eq!(
            decide_boot(&mut flash),
            BootAction::SwapBankAndReset {
                target_bank: PhysBank::Bank2
            }
        );
        assert_eq!(load_meta(&flash).unwrap().1.remaining_trials, 3);
        flash.apply_swap(PhysBank::Bank2);

        for expected_rem in [2u8, 1, 0] {
            assert!(matches!(
                decide_boot(&mut flash),
                BootAction::JumpActive { is_trial: true, .. }
            ));
            assert_eq!(load_meta(&flash).unwrap().1.remaining_trials, expected_rem);
        }

        assert_eq!(
            decide_boot(&mut flash),
            BootAction::SwapBankAndReset {
                target_bank: PhysBank::Bank1
            }
        );
        flash.apply_swap(PhysBank::Bank1);

        let writes_before = flash.write_ops;
        assert!(matches!(
            decide_boot(&mut flash),
            BootAction::JumpActive {
                is_trial: false,
                ..
            }
        ));
        assert_eq!(flash.write_ops, writes_before);
    }

    #[test]
    fn ota_confirm_persists_with_zero_wear_on_subsequent_boots() {
        let mut flash = MockDualBankFlash::new();
        flash.install_valid_image(PhysBank::Bank1, 0x11);
        flash.install_valid_image(PhysBank::Bank2, 0x22);
        stage_ota(&mut flash, 3).unwrap();

        assert_eq!(
            decide_boot(&mut flash),
            BootAction::SwapBankAndReset {
                target_bank: PhysBank::Bank2
            }
        );
        flash.apply_swap(PhysBank::Bank2);
        assert!(matches!(
            decide_boot(&mut flash),
            BootAction::JumpActive { is_trial: true, .. }
        ));

        confirm_boot(&mut flash).unwrap();
        let (w, e) = (flash.write_ops, flash.erase_ops);
        for _ in 0..5 {
            assert!(matches!(
                decide_boot(&mut flash),
                BootAction::JumpActive {
                    is_trial: false,
                    ..
                }
            ));
        }
        assert_eq!((flash.write_ops, flash.erase_ops), (w, e));
    }

    #[test]
    fn corrupt_ota_image_rejected_before_bank_swap() {
        let mut flash = MockDualBankFlash::new();
        flash.install_valid_image(PhysBank::Bank1, 0x11);
        flash.install_valid_image(PhysBank::Bank2, 0x22);
        flash.corrupt_slot_payload(PhysBank::Bank2);
        stage_ota(&mut flash, 3).unwrap();

        assert!(matches!(
            decide_boot(&mut flash),
            BootAction::JumpActive {
                is_trial: false,
                ..
            }
        ));
        assert!(!flash.swapped);
    }

    #[test]
    fn ping_pong_ecc_fault_falls_back_to_previous_sector() {
        let mut flash = MockDualBankFlash::new();
        flash.install_valid_image(PhysBank::Bank1, 0x11);
        confirm_boot(&mut flash).unwrap(); // seq=1 -> Bank1
        stage_ota(&mut flash, 3).unwrap(); // seq=2 -> Bank2

        // 模拟写入 Bank2 时断电导致 ECC 损坏：应自动回退读取 Bank1 的 seq=1
        flash.meta_ecc_poison[PhysBank::Bank2 as usize] = true;
        let (bank, rec) = load_meta(&flash).unwrap();
        assert_eq!(bank, PhysBank::Bank1);
        assert_eq!(rec.seq, 1);
        assert_eq!(rec.slot_state(), SlotState::Confirmed);

        // 下一次写入将擦除损坏的 Bank2 并恢复正常
        stage_ota(&mut flash, 2).unwrap();
        let (bank2, rec2) = load_meta(&flash).unwrap();
        assert_eq!(bank2, PhysBank::Bank2);
        assert_eq!(rec2.seq, 2);
    }

    #[test]
    fn slot_validation_rejects_ecc() {
        let mut flash = MockDualBankFlash::new();
        flash.install_valid_image(PhysBank::Bank1, 0x33);
        let addr = PhysBank::Bank1.cpu_addr(APP_SLOT_OFFSET, false);
        assert!(validate_slot_image(&flash, addr).is_some());

        flash.slot_ecc_poison[PhysBank::Bank1 as usize] = true;
        assert!(validate_slot_image(&flash, addr).is_none());
    }
}
