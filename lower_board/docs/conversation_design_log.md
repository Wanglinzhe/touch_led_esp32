# 对话需求与工程演进完整记录（Grating Lower Board v6 — STM32G431 + ESP32-S3）

> 说明：由于云端执行环境不保存原始聊天逐字日志（且长对话中途经历过上下文压缩），本文档结合完整需求脉络与 Git 提交历史，按时间顺序完整整理了本次对话的全部核心需求、技术问答、设计决策、仿真排错与最终交付清单。

---

## 一、需求演进与关键问答（按时间顺序）

### 1. 上位机 + 下位机总体架构确定（`88d0d5f` → `cfcd63b`）
- **上位机**：Waveshare `ESP32-S3-Touch-LCD-7 V1.2`，通过 `H1`（HY2.0-4P：`1:VCC, 2:GND, 3:SDA(GPIO8), 4:SCL(GPIO9)`）以 I2C（从机地址 `0x42`）与下位机通信，保留原有 STC32 串口模式，ESP-IDF v5.5.3 四种编译模式均 0 警告通过。
- **下位机主控演进**：从初版 LTC2324-12 + HME-H7P20 FPGA（RTL 保留在 `lower_board/fpga/`）优化为 **STM32G431CBT6（LQFP48）** 方案，利用片上双 ADC 同步采样与 12-bit 双通道 DAC，大幅降低 BOM 成本与板面积。
- **三路统一线序 DB15（DA-15 标准双排）**：
  - 统一引脚：`1:RXD, 2:0V, 3:TXD, 4:Z-, 5:COS-/B-, 6:SIN-/A-, 7:5V, 8:5V, 9:0V, 10:Q, 11:P, 12:Z+, 13:COS+/B+, 14:SIN+/A+, 15:NC`。
  - **J1（左侧上）**：1Vpp 模拟光栅输入（`THS4521 ×2` → `ADC1/ADC2` 同步采样 + 5V 差分 Z± + 3.3V STC32 `USART1` + 5V P/Q 限位）。
  - **J2（左侧下）**：TTL / RS-422 数字光栅输入（`AM26LV32E` 兼容 3.3V/5V 差分 → `TIM2` 32-bit 编码器 + 3.3V STC32 `USART3` + 5V P/Q 限位）。
  - **J3（顶边）**：Heydemann Q14 校准后的 1Vpp 差分输出（`DAC1` → LPF → `THS4521 ×2` → `60Ω` 串阻，接 120Ω 负载输出精确 `1.00 Vpp @ 2.50 V` 共模 + 5V 差分 Z± + 5V P/Q 转发）。

### 2. 原理图可读性、三维对齐与板尺寸优化（`6e85d42` → `a3a4680`）
- **用户要求**：修复原理图可读性差的问题；按 3D 封装将左侧 DB15（`J1/J2`）左移、顶部 DB15（`J3`）上移，顶部 Type-C 与右侧全部接插件实现严格右对齐。
- **实现**：
  - 板尺寸收束为 **`100 × 90 mm` 4 层板**（满足嘉立创 ≤100×100 mm 免费 4 层工艺），`J1/J2` 法兰齐平 `x=0`，`J3` 法兰齐平 `y=0`，`J_USB` 伸出顶边 `0.65 mm`，右侧 5 个接口严格右对齐；
  - 升级原理图至 A2 图幅、IEC 标准阻容/电感/二极管/保险丝符号与标准下垂 `GND` 符号；
  - 脚本内建 `verify_no_courtyard_overlaps(margin=0.35mm)`，保证全板 0 封装碰撞。

### 3. 复用 USB 2.0 给 5V/2A 锂电池充电（`8f05003`、`62a4ab6`）
- **用户要求**：锂电池为 XH2.54 放电输出 + Type-C 母头 5V/2A 充电输入，复用顶部 USB 2.0 端口并通过 **`SY6280` 限流开关** 实现充电；随后进一步指出充电输出口应为 **Type-C 母座** 而非 XH2.54-2P。
- **实现**：
  - 增加 **`SY6280AAC`（`U19`，`R74 = 3.3 kΩ` → 限流 `2.06 A`）** + `SS34`（`D3`）电源 OR（无电池时 USB 也可单独供电）；
  - 右侧接口定型为：**`J_BAT`（XH2.54-2P，专用于锂电池放电输入）** + **`J_CHG`（USB Type-C 16P 母座，伸出右板边 `0.65 mm`，带 `R78/R79 2×10kΩ` DFP Rp 上拉与 `D+/D-` BC1.2 DCP 短接，普通 C-to-C 短线即可 5V/2A 充电）**。

### 4. 减少网络标签、改用直连提升可读性（`76f6315`）
- **用户要求**：减少网络标签，更多采用直连方式提升原理图可读性。
- **实现**：电源主干、模拟运放反馈环、分压网络、SY6280、J3 驱动等局部电路全部改用正交直连导线与标准节点圆点。

### 5. 双 ADC 同步采样、5V 差分零位与 5V P/Q 限位（`217b38a` → `03832ce`）
- **用户确认**：
  - STM32G431 内置双 ADC 单元可硬件同步采样（`ADC1 PA0/PA1` + `ADC2 PA6/PA7`）；TTL 信号兼容 3.3V/5V（`AM26LV32E`）；
  - **J1 1Vpp 零位为 5V 差分信号** → 接入 `U7`（`AM26LV32E`）空闲第 4 通道 → `PB0`（EXTI0）；
  - **J1 / J2 的 P、Q 限位均为 5V 信号** → `4.7 kΩ` 上拉至 `V5_SYS` + `10 kΩ / 15 kΩ` 分压（高电平 `2.525 V`，安全满足 3.3V 逻辑且不超压）；
  - **下游 J3 同样需要 5V 差分零位** → 新增 **`MAX485ESA`（`U20`）** 驱动 `J3 Z+/Z-`，`OPA2365` B 通道复用作 `VOCM_2V5` 缓冲。

### 6. 主控晶振与 2 MSPS ADC 采样率适配（`180e817`）
- **用户要求**：因基本需跑满 ADC 2 MSPS 采样率，确认晶振方案并添加 **24 MHz 晶振**，同时确认 `C24 / C26 = 1 nF`。
- **实现**：
  - 在 `PF0 / PF1` 新增 **`Y1`（24 MHz ±10 ppm 12 pF 3225 晶振，`C9002`）+ `C35/C36`（`2×18 pF` C0G，`C1647`）**；
  - `J2_MODE` 移至空闲引脚 `PB2`，`D2` 改为 3.3V 电源指示灯；
  - 固件时钟切换为 **24 MHz HSE → PLL 170 MHz 主频 + 56.67 MHz ADC1/2 时钟**（12.5 周期高精度采样达 **2.26 MSPS**），PC 单元测试与 ARM Cortex-M4F 编译 0 错误 0 警告。

### 7. PCB 阻容全局主网格重构（`f43be16` → `3c81d7a`）
- **用户要求**：阻容排布方向一致、整齐对齐，进一步消除阶梯感与凌乱感。
- **实现**：全板 0603 阻容统一 0° 水平排布，重构为 5 个清晰功能岛与严格全局行列主网格（电源区 5 列矩阵、J1/J3 运放镜像双列、MCU 左右逐行镜像、底部 2×6 P/Q 矩阵），清理全部丝印压挡。

### 8. 原理图网表审计与电路仿真（`dc962e8`）
- **用户要求**：进行原理图仿真，重点核查各路 ADC 与 USB 2.0 信号线。
- **仿真拦截并修复了 2 个关键硬件隐患**：
  1. 原 `U16/U17/U18` 用 `USBLC6-2SC6`（Pin 1-6 / 3-4 内部短接）会短路差分对 → **更换为同封装 4 通道独立 ESD `SRV05-4`（`C85364`）**；
  2. 原 `U2/U3`（`THS4521`）由 `3.3V` 供电在 2.5V 光栅输入共模下余量不足 → **切换至低噪 `V5_A`（5.0 V）轨**（共模余量 +1.61 V，输出仍稳居 `0.50..2.00 V`）。
- **验证通过**：全部 15 项 ERC 与电路仿真 PASS（ADC 带宽 `2.41 MHz`、2 MSPS S/H 建立残差 `0.216 LSB`、USB 2.0 路径 `J_USB → U15 → 22Ω → PA11/PA12` 无交叉/反接、0 悬空网络）。

### 9. 4 层板自动布线、铺铜与立创 EDA 专业版导出包（`6ab9530` → `945140d`）
- **用户要求**：按标准规则完成布线与铺铜，并导出可正常导入立创 EDA 专业版的工程文件。
- **实现**：
  - 编写 C++17 A* 4 层布线器 + KiCad `ZONE_FILLER`，保持 `In1.Cu` 100% 完整无割裂 GND 平面与 `In2.Cu` 分区电源平面（`V5_A / V5_SYS / V3V3_D`），顶/底层全板 GND 铺铜 + 81 个表贴 GND 焊盘直打地孔；共生成 2,769 段走线、504 个过孔（281/291 连通，剩余 9 处 0.5 mm 密脚短飞线建议导入后推挤收尾）；
  - 打包生成立创 EDA 专业版专用导入包 `grating_lower_g431_kicad_for_lceda_pro.zip` 与嘉立创生产 Gerber 包 `grating_lower_g431_gerbers_jlcpcb.zip`。

---

## 二、Git 完整提交记录（分支 `feature/lower-board-i2c`）

```text
945140d hw: package KiCad 7 project ZIP for EasyEDA Pro import and JLCPCB Gerber ZIP
6ab9530 hw: complete 4-layer PCB routing (A* C++17), 4-layer copper pours, GND via fanout, and JLCPCB Gerbers
dc962e8 hw: fix ESD U16-U18 short (USBLC6-2SC6 -> 4-ch SRV05-4), power U2/U3 from V5_A for 2.5V CM headroom, add sim_verify.py
3c81d7a hw: refactor PCB to strict master-grid functional islands with mirror-symmetric R/C matrices
180e817 hw+fw: add 24MHz HSE crystal (Y1+2x18pF) for 170MHz/56.7MHz 2MSPS ADC and move J2_MODE to PB2
62a4ab6 hw: replace J_CHG XH2.54 with USB Type-C 5V/2A DFP charging output (10k Rp + BC1.2 DCP)
f43be16 Align all 0603 R/C passives to uniform horizontal grid on 100x90 mm PCB
03832ce Export MAX485ESA 5V diff Z KiCad & PNGs (145 parts, 0 overlaps)
84a7aa2 Add MAX485ESA 5V RS422 differential Z+- output driver for J3 and buffer VOCM_2V5
217b38a Route J1 5V diff Z through AM26LV32E Ch4 and scale 5V P/Q limits to 3.0V
76f6315 Use direct orthogonal wiring and GND symbols in schematic to reduce net label clutter
8f05003 Add SY6280AAC 2A USB-C battery charging switch, J_CHG and SS34 power-OR (147 parts, 0 overlaps)
a3a4680 Upgrade schematic to readable A2 with standard symbols; align PCB 3D edges and right connectors
c21c761 Fix all PCB courtyard overlaps on 100x90 mm board (verified 0 overlaps, >=0.35 mm clearance)
6e85d42 Resize lower board PCB to 100x90 mm with symmetric M3 mounting grid
f6957fd Add KiCad 7 schematic, 4-layer 100x98mm PCB and JLCPCB BOM/CPL for STM32G431 v6
cfcd63b Add STM32G431 v6 lower board (3x DB15, Heydemann cal DAC, STC32 host, 5V pack)
88d0d5f Add LTC2324-12/H7P20 lower board I2C link, FPGA RTL and docs
```
