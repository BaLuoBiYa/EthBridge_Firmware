# LAN9252 硬件 Bring-up 与 SPI/SQI 调试总结

## 1. 硬件架构与连接概览

本板采用 `STM32H563RGT6` (`U21`) 通过 `OCTOSPI1`（4 线 QuadSPI / SQI 模式）连接 Microchip `LAN9252I/PT` (`U11`) EtherCAT 从站控制器，外挂 `M24C64-RMN6TP` (`U12`, 64 Kbit I²C EEPROM)。

| 功能分类 | LAN9252 引脚 (`U11`) | 网络名 | 连接目标 / 配置说明 |
| :--- | :--- | :--- | :--- |
| **SPI/SQI 数据与时钟** | Pin 17 (`SI/SIO0`) | `OCTOSPI1_IO0` | `U21` `PB1` |
| | Pin 13 (`SO/SIO1`) | `OCTOSPI1_IO1` | `U21` `PB0` |
| | Pin 12 (`SIO2`) | `OCTOSPI1_IO2` | `U21` `PC2` |
| | Pin 35 (`SIO3`) | `OCTOSPI1_IO3` | `U21` `PA6` |
| | Pin 19 (`SCK`) | `OCTOSPI1_CLK` | `U21` `PB2` |
| | Pin 50 (`SCS#`) | `OCTOSPI1_NCS` | `U21` `PB10` |
| **复位与中断** | Pin 11 (`RST#`) | `CAT_NRST` | `U21` `PC14` + `R93` (4.7 kΩ 上拉至 `CAT_3V3`) |
| | Pin 44 (`IRQ`) | `CAT_IRQ` | `U21` `PC13` + `R25` (10 kΩ 上拉至 `CAT_3V3`) |
| **Bootstrap 模式脚** | Pin 48 (`CHIP_MODE0`) | `LED0` | `R46` (10 kΩ 下拉至 `GND`) -> `0` |
| | Pin 46 (`CHIP_MODE1`) | `LED1` | `R47` (10 kΩ 下拉至 `GND`) -> `0` (`00` = 双内部 PHY 模式) |
| | Pin 45 (`E2PSIZE`) | `RUN` | `R48` (10 kΩ 上拉至 `CAT_3V3`) -> `1` (双字节地址 EEPROM) |
| **I²C EEPROM** | Pin 42 / Pin 43 | `EESDA` / `EESCL` | `U12` (`M24C64`, I²C 地址 `0x50`) + 4.7 kΩ 上拉至 `CAT_3V3_DIO` |

---

## 2. 初始故障现象

1. 上电释放 `CAT_NRST` 后，通过 `OCTOSPI1` 单线 SPI (`0x03`) 读取字节序测试寄存器 `BYTE_TEST (0x0064)`、芯片 ID `ID_REV (0x0050)` 与硬件配置 `HW_CFG (0x0074)`，返回值全为 `0x0000_0000`。
2. 为 `PB0 (MISO/SO)` 开启 MCU 内部弱上拉 (`Pull::Up`) 后，所有读数变为 `0xFFFF_FFFF`，说明 LAN9252 的 `SO` 引脚在片选拉低期间**全程处于三态高阻（High-Z）**，完全未响应 SPI。
3. 实测 25 MHz 晶振 (`X2`) 正弦波起振正常，`Pin 50 (SCS#)` 芯片引脚根部波形正常，且**更换全新 LAN9252 IC 后现象完全一致**。

---

## 3. 排查路径与核心根因

### 3.1 排除原理图网表与引脚短路
- 解析全板网表 (`tools/Netlist_Schematic1_2026-11-29.net`) 核对 `U11` 全部 65 个引脚：`CAT_3V3`、`CAT_3V3_DIO` (`L9`)、内部 1.2V `CAT_1V2`、`RBIAS` (12.1 kΩ 1%)、`TESTMODE` (`GND`) 及双网口变压器中心抽头均符合官方参考设计。
- 在 `CAT_NRST = Low` 下对 6 根 SPI/SQI 引脚做上下拉与开漏 Walking-0 扫描，确认无对地、对电源及引脚间互短。
- 使用 GPIO Bit-bang 低速 SPI (~16 kHz) 同时测试 Mode 0 (`0x03` / `0x0B`) 与 Mode 3 (`0x03`) 并核对 `GPIOB_MODER` 寄存器，排除 `OCTOSPI1` 外设配置问题。

### 3.2 核心根因：全新空 EEPROM 导致 PDI 接口未激活
根据 **LAN9252 Datasheet (*Device Initialization*)**：
- `CHIP_MODE[1:0]` 仅决定内部以太网端口拓扑（2-Port / 3-Port），**并不决定 PDI 主机接口类型**。
- PDI 接口模式（SPI/SQI = `0x80`、HBI、DIGIO）存储在外部 I²C EEPROM (`M24C64`) 的 **Word 0 (`PDI Control`)** 中，且受 **Word 7 (`Checksum` CRC-8)** 保护。
- 全新贴片的 `M24C64` 内容全为 `0xFFFF`，LAN9252 上电加载校验失败，内部 `PDI Control (0x0140)` 保持 `0x00`（PDI Disabled）。**在配置验证通过前，LAN9252 会将 SPI/SQI 从机接口完全锁闭，`SO` 保持高阻态**，即使 `BYTE_TEST` 和 `ID_REV` 也无法通过 SPI 读取。

---

## 4. 在线烧录与驱动调试中的关键细节

### 4.1 通过 EtherCAT 网口在线初始化空 EEPROM (`tools/ecat_eeprom.py`)
即使 EEPROM 为空，只要 `CAT_NRST` 拉高，LAN9252 的 EtherCAT 链路层依然可响应主站原生帧 (`EtherType = 0x88A4`)。在编写与使用 `tools/ecat_eeprom.py` 时需注意：
1. **释放硬件复位**：`src/board.rs` 默认将 `cat_nrst` 初始化为 `Level::Low`，在线烧录 EEPROM 时需运行拉高 `CAT_NRST` 的固件（如 `cargo run --features lan9252-test`），并将网线插入 Port A（ECAT IN）。
2. **Linux Raw Socket 收包过滤**：需绑定 `ETH_P_ALL (0x0003)`、开启网卡 `PACKET_MR_PROMISC` 混杂模式，并通过 `addr[2] == PACKET_OUTGOING` 过滤本机发出的回环帧副本。
3. **ESC `0x0502` (EEPROM Control/Status) 错误位掩码**：
   - `Bit 14 (0x4000)`：Write Error（写错误）
   - `Bit 13 (0x2000)`：**Missing EEPROM Acknowledge**（I²C 无 ACK 应答，用于判断 `M24C64` 是否虚焊或贴反方向）
   - `Bit 12 (0x1000)`：Error Device Information（空片未加载配置时常亮）
   - `Bit 11 (0x0800)`：Checksum Error（空片 CRC 错误时常亮）
   - **注意**：对空片读写时必须只用掩码 **`0x6000`** 判断 I²C 传输成败，不能包含 `0x1800`，否则会把空片自身的未初始化状态误判为读写失败；写入有效 SII 头并执行 Reload (`0x0400`) 后，`Bit 12/11` 会自动清零。

### 4.2 STM32 `OCTOSPI1` 与 LAN9252 驱动细节 (`src/board.rs` & `src/driver/lan9252.rs`)
1. **`OCTOSPI1` 基础参数**：
   - `embassy_stm32::ospi::Config::default()` 的 `device_size` 默认为 `Other(0)`，间接寻址会直接报 `InvalidCommand`，需设为 `MemorySize::_64KiB`（覆盖 16-bit 地址空间）。
   - `clock_prescaler` 默认为 `0`（250 MHz 不分频），需分频至合理范围（当前设为 `9` -> **25 MHz**，并开启 `sample_shifting = true`）。
2. **首次 `SCS#` 上升沿唤醒**：
   - LAN9252 初始化完成后会忽略 SPI 引脚活动，直到检测到一次完整的 `SCS#` 上升沿。复位后先发一次 `0xFF` (`CMD_RESET_SQI`) 既可确保退出残留 SQI 模式，又能提供首个 `SCS#` 上升沿。
3. **`FREE_RUN` 寄存器地址**：
   - 25 MHz 自由运行计数器 `FREE_RUN` 位于 **`0x009C`**（10 ms 计数增量约 `250,000`），而 `0x005C` 是 `INT_EN` 中断使能寄存器。
4. **4 线 SQI Fast Read (`0x0B`) Dummy 周期**：
   - 进入 SQI 模式（`0x38`）后，`0x0B` Fast Read 需要 **3 个 Dummy Bytes**；由于 SQI 每个时钟传输 4 bit（半字节），3 Bytes 对应 **6 个时钟周期（`DummyCycles::_6`）**。若误设为 `DummyCycles::_2`（1 Byte），读回的 32-bit 数据会整体左移 16 位（例如 `0x87654321` 变成 `0x43210000`）。

---

## 5. 新焊板卡首次 Bring-up 标准操作流程 (SOP)

后续新贴片板卡首次上电验证 LAN9252 时，直接按以下 3 步操作即可：

1. **启动测试固件（释放 `CAT_NRST`）**
   ```bash
   cargo run --features lan9252-test
   ```
2. **网线连接电脑至 LAN9252 Port A，烧录初始 SPI 模式 EEPROM 配置**
   ```bash
   sudo python3 tools/ecat_eeprom.py --iface <网卡名> --write-spi-init
   ```
   *(若报 `ctrl=0x3880` 即 `Bit 13=1`，检查 `U12 M24C64` 焊接与 1 脚方向；Pin 1~4 一整排应接地。)*
3. **重新运行自检确认 SPI 与 4 线 SQI 通信**
   ```bash
   cargo run --features lan9252-test
   ```
   终端输出如下即代表硬件与 4 线 SQI 通信完全正常：
   ```text
   LAN9252 OK: chip=0x9252 rev=0x0001 hw_cfg=0x08000000 free_run_10ms=249908 sqi=true
   ```
