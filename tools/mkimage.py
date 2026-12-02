#!/usr/bin/env python3
"""
STM32H563RGT6 统一 A/B 分区固件镜像打包工具 (SWAP_BANK 单固件架构)

将链接在 0x0800_6400 的 App 产物（ELF 或原始 BIN）封装为带 1 KiB 前缀
16B ImageHeader 的通用镜像文件（可直接烧录至 0x0800_6000 或 OTA 写入 0x0808_6000）。
"""

import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib

IMAGE_MAGIC = 0x4842_494D  # "MBIH" (LE)
HEADER_AREA_SIZE = 0x0400  # 1 KiB
APP_VECTOR_ADDR = 0x0800_6400
APP_MAX_IMAGE_SIZE = 488 * 1024 - HEADER_AREA_SIZE  # 498,688 bytes
FLASH_WRITE_SIZE = 16
SRAM_START = 0x2000_0000
SRAM_END = 0x200A_0000


def find_objcopy() -> str:
    for tool in ("rust-objcopy", "llvm-objcopy", "arm-none-eabi-objcopy", "objcopy"):
        path = shutil.which(tool)
        if path:
            return path
    raise RuntimeError("未找到 rust-objcopy / llvm-objcopy / arm-none-eabi-objcopy，请传入原始 .bin 文件")


def load_raw_binary(input_path: str) -> bytes:
    with open(input_path, "rb") as f:
        data = f.read()
    if data[:4] != b"\x7fELF":
        return data

    objcopy = find_objcopy()
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as tmp:
        tmp_path = tmp.name
    try:
        subprocess.check_call([objcopy, "-O", "binary", input_path, tmp_path])
        with open(tmp_path, "rb") as f:
            return f.read()
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


def build_image(raw_bin: bytes) -> bytes:
    if len(raw_bin) < 8:
        raise ValueError(f"固件长度过短 ({len(raw_bin)} 字节)")

    rem = len(raw_bin) % FLASH_WRITE_SIZE
    padded = raw_bin + (b"\xff" * (FLASH_WRITE_SIZE - rem) if rem else b"")
    image_size = len(padded)

    if image_size > APP_MAX_IMAGE_SIZE:
        raise ValueError(
            f"固件大小 ({image_size} B) 超过单槽上限 ({APP_MAX_IMAGE_SIZE} B)"
        )

    initial_msp, reset_handler = struct.unpack_from("<II", padded, 0)
    if not (SRAM_START <= initial_msp <= SRAM_END and (initial_msp & 0x7) == 0):
        raise ValueError(f"向量表初始 MSP 非法: 0x{initial_msp:08X}")

    entry = reset_handler & ~1
    if (reset_handler & 1) == 0 or not (
        APP_VECTOR_ADDR <= entry < APP_VECTOR_ADDR + image_size
    ):
        raise ValueError(
            f"向量表 Reset_Handler=0x{reset_handler:08X} 不在统一运行区间 "
            f"[0x{APP_VECTOR_ADDR:08X}, 0x{APP_VECTOR_ADDR + image_size:08X})，"
            "请确认未使用 --features standalone 编译"
        )

    image_crc32 = zlib.crc32(padded) & 0xFFFF_FFFF
    hdr_prefix = struct.pack("<III", IMAGE_MAGIC, image_size, image_crc32)
    hdr_crc32 = zlib.crc32(hdr_prefix) & 0xFFFF_FFFF
    header = hdr_prefix + struct.pack("<I", hdr_crc32)
    assert len(header) == 16

    return header + b"\xff" * (HEADER_AREA_SIZE - len(header)) + padded


def main() -> int:
    parser = argparse.ArgumentParser(
        description="打包 STM32H563 SWAP_BANK 统一 App 固件镜像 (.img)"
    )
    parser.add_argument("input", help="输入 App ELF 或原始 BIN 文件路径")
    parser.add_argument("output", help="输出带 1 KiB ImageHeader 的镜像路径")
    args = parser.parse_args()

    img = build_image(load_raw_binary(args.input))
    with open(args.output, "wb") as f:
        f.write(img)

    image_size = len(img) - HEADER_AREA_SIZE
    image_crc = struct.unpack_from("<I", img, 8)[0]
    print(
        f"OK: {args.output} | total={len(img)}B (hdr=1024B + app={image_size}B) | "
        f"vtor=0x{APP_VECTOR_ADDR:08X} | crc32=0x{image_crc:08X}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
