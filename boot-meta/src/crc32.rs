//! 标准 IEEE 802.3 CRC32 纯软件实现（多项式 `0x04C1_1DB7`，反射表示 `0xEDB8_8320`）
//!
//! 16 项半字节查表仅占 64 字节只读表，支持流式分块更新，结果与 `zlib.crc32` 逐位一致。

const NIBBLE_TABLE: [u32; 16] = [
    0x0000_0000,
    0x1DB7_1064,
    0x3B6E_20C8,
    0x26D9_30AC,
    0x76DC_4190,
    0x6B6B_51F4,
    0x4DB2_6158,
    0x5005_713C,
    0xEDB8_8320,
    0xF00F_9344,
    0xD6D6_A3E8,
    0xCB61_B38C,
    0x9B64_C2B0,
    0x86D3_D2D4,
    0xA00A_E278,
    0xBDBDF21C,
];

/// 流式 IEEE 802.3 CRC32 计算器
pub struct Crc32(u32);

impl Crc32 {
    #[inline]
    pub const fn new() -> Self {
        Self(0xFFFF_FFFF)
    }

    #[inline]
    pub fn update(&mut self, data: &[u8]) {
        let mut crc = self.0;
        for &b in data {
            crc ^= u32::from(b);
            crc = (crc >> 4) ^ NIBBLE_TABLE[(crc & 0x0F) as usize];
            crc = (crc >> 4) ^ NIBBLE_TABLE[(crc & 0x0F) as usize];
        }
        self.0 = crc;
    }

    #[inline]
    pub const fn finalize(self) -> u32 {
        !self.0
    }
}

/// 计算给定字节切片的标准 IEEE 802.3 CRC32
#[inline]
pub fn ieee_crc32(data: &[u8]) -> u32 {
    let mut c = Crc32::new();
    c.update(data);
    c.finalize()
}
