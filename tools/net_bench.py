#!/usr/bin/env python3
"""
STM32H563 + LAN8720A 以太网链路稳定性 / 时延 / 吞吐率测试工具

对应固件端 task::net_bench:
  - UDP :5000 (Echo)   -> 链路丢包率、误码校验、RTT 时延与抖动
  - TCP :5001 (Sink)   -> PC -> STM32 下行吞吐率 (RX)
  - TCP :5002 (Source) -> STM32 -> PC 上行吞吐率 (TX)
"""

import argparse
import os
import socket
import statistics
import struct
import time


def percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * pct / 100.0
    lo = int(idx)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def bench_udp_latency(
    host: str,
    port: int,
    count: int,
    size: int,
    interval_ms: float,
    timeout_s: float,
) -> None:
    print(f"\n[1/3] UDP Echo 稳定性与时延测试 ({host}:{port}, {count} 包, {size} 字节)")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(timeout_s)

    payload_tail = bytes((i & 0xFF) for i in range(max(0, size - 12)))
    rtts_ms: list[float] = []
    lost = 0
    corrupted = 0

    for seq in range(count):
        t0_ns = time.perf_counter_ns()
        pkt = struct.pack("!IQ", seq, t0_ns) + payload_tail
        sock.sendto(pkt, (host, port))

        try:
            data, _ = sock.recvfrom(2048)
            t1_ns = time.perf_counter_ns()
            if data != pkt:
                corrupted += 1
            else:
                rtts_ms.append((t1_ns - t0_ns) / 1_000_000.0)
        except socket.timeout:
            lost += 1

        if interval_ms > 0:
            time.sleep(interval_ms / 1000.0)

    sock.close()

    received = len(rtts_ms)
    loss_pct = (lost / count) * 100.0 if count else 0.0
    print(
        f"  发送: {count}, 正常接收: {received}, 丢包: {lost} ({loss_pct:.2f}%), 误码: {corrupted}"
    )

    if rtts_ms:
        s = sorted(rtts_ms)
        avg = statistics.mean(s)
        jitter = statistics.stdev(s) if len(s) > 1 else 0.0
        print(
            f"  RTT (ms): min={s[0]:.3f}, avg={avg:.3f}, p50={percentile(s, 50):.3f}, "
            f"p95={percentile(s, 95):.3f}, p99={percentile(s, 99):.3f}, max={s[-1]:.3f}, "
            f"jitter={jitter:.3f}"
        )


def bench_tcp_rx(host: str, port: int, duration_s: float, chunk_size: int) -> None:
    print(f"\n[2/3] TCP 下行速率测试 PC -> STM32 ({host}:{port}, {duration_s:.1f}s)")
    sock = socket.create_connection((host, port), timeout=5.0)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    payload = os.urandom(chunk_size)
    total_bytes = 0
    t_start = time.perf_counter()
    t_end = t_start + duration_s

    while time.perf_counter() < t_end:
        sent = sock.send(payload)
        if sent == 0:
            break
        total_bytes += sent

    elapsed = time.perf_counter() - t_start
    sock.close()

    mbps = (total_bytes * 8.0) / (elapsed * 1_000_000.0)
    mibs = total_bytes / (elapsed * 1024.0 * 1024.0)
    print(f"  发送字节: {total_bytes:,} B, 耗时: {elapsed:.2f}s, 速率: {mbps:.2f} Mbps ({mibs:.2f} MiB/s)")


def bench_tcp_tx(host: str, port: int, duration_s: float, chunk_size: int) -> None:
    print(f"\n[3/3] TCP 上行速率测试 STM32 -> PC ({host}:{port}, {duration_s:.1f}s)")
    sock = socket.create_connection((host, port), timeout=5.0)
    sock.settimeout(2.0)

    total_bytes = 0
    t_start = time.perf_counter()
    t_end = t_start + duration_s

    while time.perf_counter() < t_end:
        data = sock.recv(chunk_size)
        if not data:
            break
        total_bytes += len(data)

    elapsed = time.perf_counter() - t_start
    sock.close()

    mbps = (total_bytes * 8.0) / (elapsed * 1_000_000.0)
    mibs = total_bytes / (elapsed * 1024.0 * 1024.0)
    print(f"  接收字节: {total_bytes:,} B, 耗时: {elapsed:.2f}s, 速率: {mbps:.2f} Mbps ({mibs:.2f} MiB/s)")


def main() -> None:
    parser = argparse.ArgumentParser(description="STM32 以太网链路稳定性/时延/速率测试")
    parser.add_argument("--host", default="192.168.1.12", help="开发板 IP (默认 192.168.1.12)")
    parser.add_argument("--udp-count", type=int, default=1000, help="UDP 测试包数量 (默认 1000)")
    parser.add_argument("--udp-size", type=int, default=64, help="UDP 负载字节数 (默认 64)")
    parser.add_argument("--udp-interval-ms", type=float, default=1.0, help="UDP 发包间隔 ms (默认 1.0)")
    parser.add_argument("--duration", type=float, default=5.0, help="TCP 单向测速时长 s (默认 5.0)")
    parser.add_argument("--chunk-size", type=int, default=16384, help="TCP 读写块大小 (默认 16384)")
    args = parser.parse_args()

    bench_udp_latency(
        host=args.host,
        port=5000,
        count=args.udp_count,
        size=args.udp_size,
        interval_ms=args.udp_interval_ms,
        timeout_s=0.5,
    )
    bench_tcp_rx(host=args.host, port=5001, duration_s=args.duration, chunk_size=args.chunk_size)
    bench_tcp_tx(host=args.host, port=5002, duration_s=args.duration, chunk_size=args.chunk_size)


if __name__ == "__main__":
    main()
