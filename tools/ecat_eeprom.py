#!/usr/bin/env python3
"""
EtherCAT (EtherType 0x88A4) 原生帧探测与 LAN9252 EEPROM (M24C64) 在线烧录工具
"""

import argparse
import socket
import struct
import time

ETH_P_ALL = 0x0003
ETH_P_ECAT = 0x88A4
PACKET_OUTGOING = 4
CMD_BRD = 0x07
CMD_BWR = 0x08


def crc8_sii(data: bytes) -> int:
    """ETG.1000 EtherCAT SII Word 7 CRC-8 (poly=0x07, init=0xFF)"""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


class EcatRaw:
    def __init__(self, iface: str):
        self.iface = iface
        self.sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETH_P_ALL))
        self.sock.bind((iface, ETH_P_ALL))
        # 开启混杂模式，确保网卡不会过滤返回的 EtherCAT 帧
        if_idx = socket.if_nametoindex(iface)
        PACKET_ADD_MEMBERSHIP = 1
        PACKET_MR_PROMISC = 1
        SOL_PACKET = 263
        self.sock.setsockopt(
            SOL_PACKET,
            PACKET_ADD_MEMBERSHIP,
            struct.pack("IHH8s", if_idx, PACKET_MR_PROMISC, 0, b""),
        )
        self.src_mac = self.sock.getsockname()[4]
        self.sock.settimeout(0.5)
        self.idx = 1

    def close(self) -> None:
        self.sock.close()

    def _xfer(self, cmd: int, ado: int, data: bytes) -> tuple[bytes, int]:
        idx = self.idx & 0xFF
        self.idx += 1

        dgram_hdr = struct.pack("<BBHHH", cmd, idx, 0x0000, ado, len(data)) + struct.pack("<H", 0x0000)
        dgram = dgram_hdr + data + struct.pack("<H", 0x0000)
        ecat_hdr = struct.pack("<H", (len(dgram) & 0x7FF) | (1 << 12))
        eth_hdr = b"\xff\xff\xff\xff\xff\xff" + self.src_mac + struct.pack("!H", ETH_P_ECAT)
        frame = eth_hdr + ecat_hdr + dgram
        if len(frame) < 60:
            frame += b"\x00" * (60 - len(frame))

        self.sock.send(frame)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            try:
                rx, addr = self.sock.recvfrom(1514)
            except socket.timeout:
                break
            if len(addr) >= 3 and addr[2] == PACKET_OUTGOING:
                continue
            if len(rx) < 14 + 2 + 12 + len(data):
                continue
            eth_type = struct.unpack("!H", rx[12:14])[0]
            if eth_type != ETH_P_ECAT:
                continue
            rx_cmd, rx_idx = rx[16], rx[17]
            if rx_cmd == cmd and rx_idx == idx:
                rx_data = rx[26 : 26 + len(data)]
                wkc = struct.unpack("<H", rx[26 + len(data) : 28 + len(data)])[0]
                return rx_data, wkc
        raise TimeoutError(f"EtherCAT timeout (cmd={cmd:#x}, ado={ado:#06x})")

    def brd(self, ado: int, length: int) -> tuple[bytes, int]:
        return self._xfer(CMD_BRD, ado, b"\x00" * length)

    def bwr(self, ado: int, data: bytes) -> int:
        _, wkc = self._xfer(CMD_BWR, ado, data)
        return wkc

    def eeprom_wait_idle(self) -> int:
        for _ in range(100):
            ctrl = struct.unpack("<H", self.brd(0x0502, 2)[0])[0]
            if (ctrl & 0x8000) == 0:
                return ctrl
            time.sleep(0.002)
        raise TimeoutError("EEPROM busy timeout")

    def eeprom_clear_errors(self) -> None:
        self.bwr(0x0502, struct.pack("<H", 0x0000))

    def eeprom_read_word(self, word_addr: int) -> int:
        self.eeprom_wait_idle()
        self.bwr(0x0504, struct.pack("<I", word_addr))
        self.bwr(0x0502, struct.pack("<H", 0x0100))  # Read command (bits 10:8 = 001)
        ctrl = self.eeprom_wait_idle()
        if ctrl & 0x6000:
            raise RuntimeError(f"EEPROM read error ctrl={ctrl:#06x}")
        return struct.unpack("<H", self.brd(0x0508, 2)[0])[0]

    def eeprom_write_word(self, word_addr: int, val: int) -> None:
        self.eeprom_wait_idle()
        self.bwr(0x0504, struct.pack("<I", word_addr))
        self.bwr(0x0508, struct.pack("<H", val))
        self.bwr(0x0502, struct.pack("<H", 0x0201))  # Write command (010) + Write enable (bit 0)
        ctrl = self.eeprom_wait_idle()
        if ctrl & 0x6000:
            raise RuntimeError(f"EEPROM write error at word {word_addr:#x}: ctrl={ctrl:#06x}")

    def eeprom_reload(self) -> int:
        self.eeprom_wait_idle()
        self.bwr(0x0502, struct.pack("<H", 0x0400))  # Reload command (100)
        return self.eeprom_wait_idle()


def build_minimal_spi_sii() -> list[int]:
    """构造最小有效 LAN9252 SPI/SQI 模式 EEPROM 前 16 个 Word (32 字节)"""
    words = [0x0000] * 16
    words[0] = 0x0080  # PDI Control = 0x80 (SPI/SQI)
    words[1] = 0x0000  # PDI Config
    words[2] = 0x03E8  # Sync Impulse Length = 1000 * 10ns
    words[3] = 0x0000  # Extended PDI Config
    words[4] = 0x0000  # Configured Station Alias
    words[5] = 0x0000  # Reserved
    words[6] = 0x0000  # Reserved
    raw_14 = b"".join(struct.pack("<H", w) for w in words[:7])
    words[7] = crc8_sii(raw_14)  # Low byte = CRC8(words[0..7])

    # Standard Identity (Vendor ID, Product Code, Revision, Serial)
    words[8] = 0x04D8   # Vendor ID low (Microchip)
    words[9] = 0x0000   # Vendor ID high
    words[10] = 0x0001  # Product Code low
    words[11] = 0x0000  # Product Code high
    words[12] = 0x0001  # Revision low
    words[13] = 0x0000  # Revision high
    words[14] = 0x0001  # Serial low
    words[15] = 0x0000  # Serial high
    return words


def main() -> None:
    parser = argparse.ArgumentParser(description="LAN9252 EtherCAT EEPROM 探测与烧录")
    parser.add_argument("--iface", default="enp0s31f6", help="网卡名 (默认 enp0s31f6)")
    parser.add_argument("--write-spi-init", action="store_true", help="写入最小 SPI 模式 EEPROM 头")
    args = parser.parse_args()

    ec = EcatRaw(args.iface)
    try:
        esc_info = None
        wkc = 0
        for attempt in range(1, 11):
            try:
                esc_info, wkc = ec.brd(0x0000, 8)
                break
            except TimeoutError:
                print(f"探测尝试 {attempt}/10 超时，继续重试...")
                time.sleep(0.2)
        if esc_info is None:
            raise TimeoutError("连续 10 次未收到 EtherCAT 从站回包 (请用 tcpdump -i enp0s31f6 ether proto 0x88a4 确认)")
        esc_type, rev, build, fmmu, sm, ram, ports = struct.unpack("<BBHBBBB", esc_info)
        print(f"ESC 探测成功! WKC={wkc}, Type={esc_type:#04x}, Rev={rev:#04x}, Build={build:#06x}, Ports={ports}")
        if wkc == 0:
            raise RuntimeError("未检测到 EtherCAT 从站 (WKC=0)，请检查网线是否插在 LAN9252 Port 0 (ECAT IN)")

        ctrl = struct.unpack("<H", ec.brd(0x0502, 2)[0])[0]
        pdi_ctrl = ec.brd(0x0140, 2)[0]
        print(f"EEPROM Ctrl/Stat (0x0502) = {ctrl:#06x} (Bit13=ACK_ERR, Bit12=NOT_LOADED, Bit11=CRC_ERR, Bit7=2B_ADDR)")
        print(f"PDI Control (0x0140..0x0141) = {pdi_ctrl[0]:#04x} {pdi_ctrl[1]:#04x}")
        ec.eeprom_clear_errors()
        ctrl_after_clr = struct.unpack("<H", ec.brd(0x0502, 2)[0])[0]
        print(f"After clear (0x0502) = {ctrl_after_clr:#06x}")

        before = [ec.eeprom_read_word(i) for i in range(16)]
        print("当前 EEPROM [0x00..0x0F]:", " ".join(f"{w:04x}" for w in before))

        if args.write_spi_init:
            # 确保 ESC 拥有 EEPROM 控制权 (0x0500 = 0x00)
            ec.bwr(0x0500, b"\x00")
            words = build_minimal_spi_sii()
            print("写入 SPI 模式 SII 头:", " ".join(f"{w:04x}" for w in words))
            for idx, val in enumerate(words):
                ec.eeprom_write_word(idx, val)
            after = [ec.eeprom_read_word(i) for i in range(16)]
            print("回读 EEPROM [0x00..0x0F]:", " ".join(f"{w:04x}" for w in after))
            if after != words:
                raise RuntimeError("EEPROM 回读校验不一致!")
            reload_ctrl = ec.eeprom_reload()
            print(f"EEPROM 烧录与校验成功! Reload ctrl={reload_ctrl:#06x}")
    finally:
        ec.close()


if __name__ == "__main__":
    main()
