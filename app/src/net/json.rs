//! 极简零分配 UTF-8 JSON 解析与序列化辅助工具（面向 `0x88B7` `CFG_SETTING` / `CFG_ACTION`）

#![forbid(unsafe_code)]

use core::fmt;

/// 零分配只读 JSON 扫描游标
pub struct JsonCursor<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonCursor<'a> {
    #[inline]
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, pos: 0 }
    }

    pub fn skip_ws(&mut self) {
        while let Some(&b) = self.bytes.get(self.pos) {
            if matches!(b, b' ' | b'\t' | b'\r' | b'\n') {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    #[inline]
    pub fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.bytes.get(self.pos).copied()
    }

    pub fn expect_byte(&mut self, expected: u8) -> Result<(), ()> {
        self.skip_ws();
        match self.bytes.get(self.pos) {
            Some(&b) if b == expected => {
                self.pos += 1;
                Ok(())
            }
            _ => Err(()),
        }
    }

    /// 确认已消费完整个 JSON 输入（仅允许尾部空白）
    pub fn finish(&mut self) -> Result<(), ()> {
        self.skip_ws();
        if self.pos == self.bytes.len() {
            Ok(())
        } else {
            Err(())
        }
    }

    /// 解析不带转义的 JSON 字符串字面量，返回内部 UTF-8 切片
    pub fn parse_str(&mut self) -> Result<&'a str, ()> {
        self.expect_byte(b'"')?;
        let start = self.pos;
        while let Some(&b) = self.bytes.get(self.pos) {
            match b {
                b'"' => {
                    let slice = &self.bytes[start..self.pos];
                    self.pos += 1;
                    return core::str::from_utf8(slice).map_err(|_| ());
                }
                // 拒绝控制字符与未支持的反斜杠转义，避免语义歧义
                0x00..=0x1F | b'\\' => return Err(()),
                _ => self.pos += 1,
            }
        }
        Err(())
    }

    /// 解析无符号十进制 `u32` 整数
    pub fn parse_u32(&mut self) -> Result<u32, ()> {
        self.skip_ws();
        let start = self.pos;
        let mut val: u32 = 0;
        while let Some(&b) = self.bytes.get(self.pos) {
            if b.is_ascii_digit() {
                val = val
                    .checked_mul(10)
                    .and_then(|v| v.checked_add(u32::from(b - b'0')))
                    .ok_or(())?;
                self.pos += 1;
            } else {
                break;
            }
        }
        if self.pos == start {
            return Err(());
        }
        // JSON 规范禁止前导零（如 `01`），仅允许单个 `0`
        if self.pos - start > 1 && self.bytes[start] == b'0' {
            return Err(());
        }
        Ok(val)
    }

    #[inline]
    pub fn parse_u16(&mut self) -> Result<u16, ()> {
        u16::try_from(self.parse_u32()?).map_err(|_| ())
    }

    #[inline]
    pub fn parse_u8(&mut self) -> Result<u8, ()> {
        u8::try_from(self.parse_u32()?).map_err(|_| ())
    }

    /// 解析 JSON 布尔值 `true` / `false`
    pub fn parse_bool(&mut self) -> Result<bool, ()> {
        self.skip_ws();
        if self.bytes[self.pos..].starts_with(b"true") {
            self.pos += 4;
            Ok(true)
        } else if self.bytes[self.pos..].starts_with(b"false") {
            self.pos += 5;
            Ok(false)
        } else {
            Err(())
        }
    }

    /// 解析 JSON 对象 `{ "k": v, ... }`，对每个键值对回调 `on_field`
    pub fn parse_object(
        &mut self,
        mut on_field: impl FnMut(&'a str, &mut Self) -> Result<(), ()>,
    ) -> Result<(), ()> {
        self.expect_byte(b'{')?;
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(());
        }
        loop {
            let key = self.parse_str()?;
            self.expect_byte(b':')?;
            on_field(key, self)?;
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(());
                }
                _ => return Err(()),
            }
        }
    }

    /// 解析 JSON 数组 `[ elem, ... ]`，对每个元素回调 `on_elem`
    pub fn parse_array(
        &mut self,
        mut on_elem: impl FnMut(&mut Self) -> Result<(), ()>,
    ) -> Result<(), ()> {
        self.expect_byte(b'[')?;
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(());
        }
        loop {
            on_elem(self)?;
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b']') => {
                    self.pos += 1;
                    return Ok(());
                }
                _ => return Err(()),
            }
        }
    }
}

/// 零分配定长缓冲区 UTF-8 写入器（实现 `core::fmt::Write`）
pub struct JsonWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
    overflow: bool,
}

impl<'a> JsonWriter<'a> {
    #[inline]
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            pos: 0,
            overflow: false,
        }
    }

    #[inline]
    pub fn finish(self) -> Option<usize> {
        if self.overflow { None } else { Some(self.pos) }
    }
}

impl fmt::Write for JsonWriter<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let end = self.pos.saturating_add(bytes.len());
        if end > self.buf.len() {
            self.overflow = true;
            return Err(fmt::Error);
        }
        self.buf[self.pos..end].copy_from_slice(bytes);
        self.pos = end;
        Ok(())
    }
}
