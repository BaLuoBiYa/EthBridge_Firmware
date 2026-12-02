//! 跨物理 Bank 双扇区 Ping-Pong 元数据 (`MetaRecord`) 与最小 A/B 回退状态机
//!
//! 每个物理 Bank 的 Meta 扇区（Sector 2）仅在偏移 `+0` 存放单条 16 字节（1 个 Flash 四字）记录；
//! 每次更新擦写较旧侧扇区并写入 `seq + 1`，掉电绝对原子且启动只需读取 2 次 16 字节。

use crate::crc32::ieee_crc32;
use crate::image::{ValidatedImage, validate_slot_image};
use crate::layout::{APP_SLOT_OFFSET, FLASH_WRITE_SIZE, META_OFFSET, PhysBank};

/// 元数据记录魔数 `"MDHB"` (LE)
pub const META_MAGIC: u32 = 0x4842_4D44;
/// 单条记录长度：16 字节（恰好 1 个 STM32H5 128-bit Flash 四字）
pub const META_RECORD_SIZE: usize = FLASH_WRITE_SIZE;
/// `fallback_bank` 为空时的编码值
pub const NO_BANK: u8 = 0xFF;

/// Flash 底层操作错误
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum FlashError {
    Ecc,
    Program,
}

/// 分区激活状态
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum SlotState {
    Confirmed = 1,
    PendingTrial = 2,
}

impl SlotState {
    #[inline]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Confirmed),
            2 => Some(Self::PendingTrial),
            _ => None,
        }
    }
}

/// 16 字节（16 字节对齐）元数据记录
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[repr(C, align(16))]
pub struct MetaRecord {
    pub magic: u32,
    pub seq: u32,
    pub active_bank: u8,
    pub fallback_bank: u8,
    pub state: u8,
    pub remaining_trials: u8,
    pub record_crc32: u32,
}

const _: () = assert!(core::mem::size_of::<MetaRecord>() == META_RECORD_SIZE);

impl MetaRecord {
    pub fn new(
        seq: u32,
        active_bank: PhysBank,
        fallback_bank: Option<PhysBank>,
        state: SlotState,
        remaining_trials: u8,
    ) -> Self {
        let mut rec = Self {
            magic: META_MAGIC,
            seq,
            active_bank: active_bank as u8,
            fallback_bank: fallback_bank.map_or(NO_BANK, |b| b as u8),
            state: state as u8,
            remaining_trials,
            record_crc32: 0,
        };
        let raw = rec.to_bytes();
        rec.record_crc32 = ieee_crc32(&raw[..12]);
        rec
    }

    pub fn to_bytes(&self) -> [u8; META_RECORD_SIZE] {
        let mut out = [0u8; META_RECORD_SIZE];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..8].copy_from_slice(&self.seq.to_le_bytes());
        out[8] = self.active_bank;
        out[9] = self.fallback_bank;
        out[10] = self.state;
        out[11] = self.remaining_trials;
        out[12..16].copy_from_slice(&self.record_crc32.to_le_bytes());
        out
    }

    pub fn parse(raw: &[u8; META_RECORD_SIZE]) -> Option<Self> {
        let magic = u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if magic != META_MAGIC {
            return None;
        }
        let stored_crc = u32::from_le_bytes([raw[12], raw[13], raw[14], raw[15]]);
        if ieee_crc32(&raw[..12]) != stored_crc {
            return None;
        }
        PhysBank::from_u8(raw[8])?;
        if raw[9] != NO_BANK {
            PhysBank::from_u8(raw[9])?;
        }
        SlotState::from_u8(raw[10])?;

        Some(Self {
            magic,
            seq: u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]),
            active_bank: raw[8],
            fallback_bank: raw[9],
            state: raw[10],
            remaining_trials: raw[11],
            record_crc32: stored_crc,
        })
    }

    #[inline]
    pub fn active(&self) -> PhysBank {
        PhysBank::from_u8(self.active_bank).unwrap_or(PhysBank::Bank1)
    }

    #[inline]
    pub fn fallback(&self) -> Option<PhysBank> {
        if self.fallback_bank == NO_BANK {
            None
        } else {
            PhysBank::from_u8(self.fallback_bank)
        }
    }

    #[inline]
    pub fn slot_state(&self) -> SlotState {
        SlotState::from_u8(self.state).unwrap_or(SlotState::Confirmed)
    }
}

/// 统一最小 Flash 访问抽象（同时服务元数据与镜像校验）
pub trait BootFlash {
    fn swapped(&self) -> bool;
    fn read_checked(&self, cpu_addr: u32, buf: &mut [u8]) -> Result<(), FlashError>;
    fn write_quadword(
        &mut self,
        cpu_addr: u32,
        data: &[u8; FLASH_WRITE_SIZE],
    ) -> Result<(), FlashError>;
    fn erase_meta_sector(&mut self, bank: PhysBank) -> Result<(), FlashError>;
}

/// 从物理 `Bank 1` 与 `Bank 2` 的 Meta 扇区偏移 `+0` 读取最新有效记录（仅 2 次 16B 读取）
pub fn load_meta<F: BootFlash>(flash: &F) -> Option<(PhysBank, MetaRecord)> {
    let swapped = flash.swapped();
    let read_one = |bank: PhysBank| -> Option<MetaRecord> {
        let mut buf = [0u8; META_RECORD_SIZE];
        flash
            .read_checked(bank.cpu_addr(META_OFFSET, swapped), &mut buf)
            .ok()?;
        MetaRecord::parse(&buf)
    };

    match (read_one(PhysBank::Bank1), read_one(PhysBank::Bank2)) {
        (None, None) => None,
        (Some(r1), None) => Some((PhysBank::Bank1, r1)),
        (None, Some(r2)) => Some((PhysBank::Bank2, r2)),
        (Some(r1), Some(r2)) => {
            if (r2.seq.wrapping_sub(r1.seq) as i32) > 0 {
                Some((PhysBank::Bank2, r2))
            } else {
                Some((PhysBank::Bank1, r1))
            }
        }
    }
}

/// 原子 Ping-Pong 写入下一条元数据：擦除较旧侧物理 Bank Meta 扇区后写入 `seq + 1`
pub fn save_meta<F: BootFlash>(
    flash: &mut F,
    active_bank: PhysBank,
    fallback_bank: Option<PhysBank>,
    state: SlotState,
    remaining_trials: u8,
) -> Result<MetaRecord, FlashError> {
    let (write_bank, next_seq) = match load_meta(flash) {
        Some((cur_bank, rec)) => (cur_bank.other(), rec.seq.wrapping_add(1)),
        None => (PhysBank::Bank1, 1),
    };

    let rec = MetaRecord::new(
        next_seq,
        active_bank,
        fallback_bank,
        state,
        remaining_trials,
    );
    flash.erase_meta_sector(write_bank)?;
    let addr = write_bank.cpu_addr(META_OFFSET, flash.swapped());
    flash.write_quadword(addr, &rec.to_bytes())?;
    Ok(rec)
}

/// Bootloader 最终执行的动作裁决
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum BootAction {
    /// 直接跳转至当前映射到 `0x0800_6400` 的激活 Bank App
    JumpActive {
        is_trial: bool,
        image: ValidatedImage,
    },
    /// 先确保 Bootloader 镜像已同步至对侧 Bank，再翻转硬件 `SWAP_BANK` 并软复位
    SwapBankAndReset { target_bank: PhysBank },
    /// 双 Bank 均无合法固件，进入安全待机等待 SWD 烧录
    WaitProgram,
}

/// 核心 A/B 启动裁决与自动回退状态机
pub fn decide_boot<F: BootFlash>(flash: &mut F) -> BootAction {
    let swapped = flash.swapped();
    let curr_bank = PhysBank::active(swapped);
    let other_bank = curr_bank.other();

    // 1. 出厂全空元数据：优先激活侧，其次对侧
    let Some((_, rec)) = load_meta(flash) else {
        if let Some(image) = validate_slot_image(flash, curr_bank.cpu_addr(APP_SLOT_OFFSET, swapped))
        {
            return BootAction::JumpActive {
                is_trial: false,
                image,
            };
        }
        if validate_slot_image(flash, other_bank.cpu_addr(APP_SLOT_OFFSET, swapped)).is_some() {
            return BootAction::SwapBankAndReset {
                target_bank: other_bank,
            };
        }
        return BootAction::WaitProgram;
    };

    let target_bank = rec.active();
    let fallback_bank = rec.fallback().unwrap_or_else(|| target_bank.other());
    let state = rec.slot_state();

    // 2. 试运行次数耗尽 -> 自动回退至 fallback_bank
    if state == SlotState::PendingTrial && rec.remaining_trials == 0 {
        if let Some(fb_img) =
            validate_slot_image(flash, fallback_bank.cpu_addr(APP_SLOT_OFFSET, swapped))
        {
            let _ = save_meta(flash, fallback_bank, None, SlotState::Confirmed, 0);
            return if fallback_bank == curr_bank {
                BootAction::JumpActive {
                    is_trial: false,
                    image: fb_img,
                }
            } else {
                BootAction::SwapBankAndReset {
                    target_bank: fallback_bank,
                }
            };
        }
        if let Some(tgt_img) =
            validate_slot_image(flash, target_bank.cpu_addr(APP_SLOT_OFFSET, swapped))
        {
            return if target_bank == curr_bank {
                BootAction::JumpActive {
                    is_trial: false,
                    image: tgt_img,
                }
            } else {
                BootAction::SwapBankAndReset { target_bank }
            };
        }
        return BootAction::WaitProgram;
    }

    // 3. 在目标 Bank 当前映射窗口预检镜像合法性
    if let Some(tgt_img) =
        validate_slot_image(flash, target_bank.cpu_addr(APP_SLOT_OFFSET, swapped))
    {
        if target_bank != curr_bank {
            return BootAction::SwapBankAndReset { target_bank };
        }
        if state == SlotState::PendingTrial {
            let _ = save_meta(
                flash,
                target_bank,
                Some(fallback_bank),
                SlotState::PendingTrial,
                rec.remaining_trials.saturating_sub(1),
            );
            return BootAction::JumpActive {
                is_trial: true,
                image: tgt_img,
            };
        }
        return BootAction::JumpActive {
            is_trial: false,
            image: tgt_img,
        };
    }

    // 4. 目标镜像损坏 -> 切前拦截并回退至 fallback_bank
    if let Some(fb_img) =
        validate_slot_image(flash, fallback_bank.cpu_addr(APP_SLOT_OFFSET, swapped))
    {
        let _ = save_meta(flash, fallback_bank, None, SlotState::Confirmed, 0);
        return if fallback_bank == curr_bank {
            BootAction::JumpActive {
                is_trial: false,
                image: fb_img,
            }
        } else {
            BootAction::SwapBankAndReset {
                target_bank: fallback_bank,
            }
        };
    }

    BootAction::WaitProgram
}

/// 供运行态 App 在写完非激活 Bank OTA 固件后调用：标记对侧 Bank 进入试运行态
pub fn stage_ota<F: BootFlash>(flash: &mut F, max_trials: u8) -> Result<MetaRecord, FlashError> {
    let curr_bank = PhysBank::active(flash.swapped());
    save_meta(
        flash,
        curr_bank.other(),
        Some(curr_bank),
        SlotState::PendingTrial,
        max_trials.max(1),
    )
}

/// 供新固件在试运行自检通过后调用：将当前运行 Bank 转正为 `Confirmed`
pub fn confirm_boot<F: BootFlash>(flash: &mut F) -> Result<Option<MetaRecord>, FlashError> {
    let curr_bank = PhysBank::active(flash.swapped());
    if let Some((_, rec)) = load_meta(flash)
        && rec.active() == curr_bank
        && rec.slot_state() == SlotState::Confirmed
    {
        return Ok(None);
    }
    Ok(Some(save_meta(
        flash,
        curr_bank,
        None,
        SlotState::Confirmed,
        0,
    )?))
}
