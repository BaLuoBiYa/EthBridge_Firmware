# EthBridge Firmware

基于 **STM32H563RGT6**（Cortex-M33，双 Bank 1 MiB Flash）的工业以太网桥接固件与极简 `SWAP_BANK` A/B 安全启动加载器（Bootloader）。

> 发布与版本说明：[EthBridge Release Wiki](https://wiki.qryy.fun/zh/finished/ethbridge/release)

## 目录结构

```text
Firmware/
├── .cargo/config.toml      # 默认编译目标 thumbv8m.main-none-eabihf 与 probe-rs runner
├── Cargo.toml              # Cargo Workspace 根配置（default-members: bootloader, app）
├── rust-toolchain.toml     # Rust 工具链配置（stable）
├── boot-meta/              # no_std 共享库：Flash 分区布局、ImageHeader、Ping-Pong 元数据与回退状态机
├── bootloader/             # 极简 A/B Bootloader（ECC NMI 容错、IWDG 试启动、SWAP_BANK 切换）
├── app/                    # 主应用程序（package 名 Firmware：ETH / RS485 / FDCAN / OTA）
├── tools/mkimage.py        # 固件打包脚本（生成 1 KiB 头 + 16B 对齐 App 镜像）
└── docs/                   # 协议规范、上位机配置模板与硬件调试笔记
    ├── protocol.md         # 二层以太网协议规范（0x88B5 / 0x88B6 / 0x88B7）
    ├── ethbridge.json      # 上位机统一配置模板（RS-485 + CAN/FDCAN）
    └── lan9252_bringup_notes.md
```

## 外设与功能状态

| 模块 / 外设 | 通道标识 | 状态 | 说明 |
| --- | --- | :---: | --- |
| 二层以太网与控制面 | `0x88B6` / `0x88B7` | **已实现** | 节点发现、心跳、看门狗与 `SAFE_STOP`、通道状态/统计/清队列、A/B OTA 升级 |
| RS-485（4 路） | `usart1/6`, `uart4/5:rs485` | **已实现** | `CFG_SETTING` 运行期热重配、`safe_stop_seq` + `0x88B6` 原始字节透传 |
| CAN / FDCAN（2 路） | `fdcan1/2:can` | **已实现** | 100 MHz 内核时钟，支持 CAN 2.0A/2.0B 与 5 Mbps CAN-FD BRS + 硬件 TDC、`CFG_SETTING` / `safe_stop_seq` / `bus_recover` + `0x88B6` 透传 |
| WS2812 状态指示灯 | 板载 RGB LED | **已实现** | 分层优先级指示 OTA、重启、`SAFE_STOP`、以太网链路与运行态 |
| EtherCAT（LAN9252） | `lan9252:ecat` | **未实现** | 暂未接入数据面与控制面转发（仅含底层驱动与 `lan9252-test` 自检） |
| I2S 音频 | `i2s2:audio` | **未实现** | 暂未接入数据面与控制面转发 |

## 状态指示灯说明（WS2812）

按优先级从高到低显示，高优先级状态解除后自动恢复当前运行态灯效：

| 优先级 | 系统状态 | 灯效 | 说明 |
| :---: | --- | --- | --- |
| 1 | OTA 错误 / 试运行超时 | 红灯快闪（150ms） | 擦写或 CRC32 校验失败、即将回退 |
| 2 | OTA 擦除 / 写入中 | 黄灯亮 / 明暗交替 | 正在刷写非活动 Bank，请勿断电 |
| 3 | OTA 校验通过待重启 | 绿灯快闪（200ms） | 新固件已就绪，等待重启激活 |
| 4 | OTA 试运行待确认 | 青灯慢闪（500ms） | 新固件试运行中，等待链路或上位机确认 |
| 5 | 正在重启（`REBOOT`） | 白灯常亮 | 收到重启指令或看门狗触发复位前 |
| 6 | 安全停机（`SAFE_STOP`） | 红灯闪烁（300ms） | 看门狗超时、断链保护或上位机急停 |
| 7 | 以太网断链（`Link Down`） | 蓝灯慢闪（500ms） | 节点已启动，等待以太网物理链路 UP |
| 8 | 链路正常待机（`INIT` / `READY`） | 蓝灯常亮 | 链路已通，等待上位机配置并切入 `RUN` |
| 9 | 正常运行（`RUN`） | 绿灯常亮 | 链路正常且处于透传运行态 |

## Flash 分区布局（单 Bank 512 KiB 对称）

| 区域 | 偏移范围 | 大小 | 扇区 | 说明 |
| --- | --- | --- | --- | --- |
| `Bootloader` | `0x0800_0000..0x0800_4000` | 16 KiB | Sector 0..=1 | 切换 `SWAP_BANK` 前自动镜像至对侧 Bank |
| `Meta` | `0x0800_4000..0x0800_6000` | 8 KiB | Sector 2 | 双 Bank Ping-Pong 16B 元数据记录 |
| `App` | `0x0800_6000..0x0808_0000` | 488 KiB | Sector 3..=63 | `1 KiB` 镜像头 + 向量表（`0x0800_6400`）与代码 |

## 环境准备

- Rust 工具链：按 `rust-toolchain.toml` 自动安装 `stable` 及 target `thumbv8m.main-none-eabihf`
- 烧录调试：`probe-rs`（默认芯片参数 `STM32H563RGTx`）
- 镜像打包：`python3` 与 `arm-none-eabi-objcopy`（或 `llvm-objcopy` / `rust-objcopy`）

## 构建与编译参数

### 1. 构建全工作区（Bootloader + App）

```bash
cargo build --release
```

### 2. 单独构建 Bootloader

```bash
# 极简生产版（关闭 RTT 日志，约 4 KiB）
cargo build -p bootloader --release

# 开启 defmt RTT 调试日志
cargo build -p bootloader --features defmt
```

### 3. 单独构建主程序 (`Firmware`)

```bash
# 默认模式：链接在 0x0800_6400（最大 487 KiB），配合 Bootloader 运行
cargo build -p Firmware --release

# 独立模式：直接链接在 0x0800_0000（1024 KiB），脱离 Bootloader 裸机调试
cargo build -p Firmware --release --features standalone
```

`app`（`Firmware`）支持的功能与测试 feature：
- `standalone`：独立运行于 `0x0800_0000`（不经过 Bootloader）
- `net-bench` / `rs485-test` / `can-test` / `lan9252-test`：外设专项测试模式

### 4. 运行主机端单元测试

```bash
cargo test -p boot-meta --target $(rustc -vV | awk '/host:/ {print $2}')
```

## 打包与烧录

```bash
# 1. 生成带 ImageHeader 与 CRC32 的统一 App 镜像（用于 OTA 或烧录至 0x0800_6000）
python3 tools/mkimage.py target/thumbv8m.main-none-eabihf/release/Firmware firmware.img

# 2. 烧录并运行 Bootloader 或独立 App（通过 .cargo/config.toml 中的 probe-rs runner）
cargo run -p bootloader --release
cargo run -p Firmware --release --features standalone
```

> 日志级别通过 `.cargo/config.toml` 中的 `DEFMT_LOG=info` 控制，可通过环境变量临时覆盖（如 `DEFMT_LOG=debug`）。
