# STM32G431 1Vpp → 李萨如圆矫正 → 1000 倍 TTL 细分工程 (`stm32g431_interp1000`)

本工程为独立新建的 **STM32G431CBT6**（Keil MDK / ARMCLANG V6 / C++17 零堆内存）工程，复用现有调试盒 PCB（`ProPrj_touch_lcd_0DRC_FIXED_main`）：

- **输入（J1 DB15）**：采集 1Vpp 差分 `SIN±/COS±`（100 kHz 双 ADC 同步采样 + 4× 硬件过采样 → 14 位），抓取 `Z±` 零位脉冲及 `P/Q` 限位。
- **矫正（在线 5 参数 Heydemann 椭圆拟合）**：32 扇区均匀角度覆盖采样（避免静止/变速偏置），后台双精度正规方程求解直流偏置 `o_s, o_c`、幅值 `A_s, A_c` 和正交相位误差 `sin(δ)`，中断内使用纯定点 Q14 实时矫正。
- **细分（1000 完整 A/B 周期 / 1Vpp 周期 = 4000 正交边沿）**：配合硬件 **CORDIC**（~35 ns）做 `atan2` 与模长计算，20 µm 栅距下 4× 鉴相后分辨率为 **5 nm**（`20 µm / 4 / 1000`），内置可调迟滞死区与丢信号（LOS）保护。
- **输出（仅 J3 DB15 差分输出，保留 `PA8/PA9` 给 I2C）**：使用优先级 0 的 `TIM7` 定时器匀速输出无跳变格雷码 `A±/B±/Z±` 方波。

> 本工程**不会修改**现有调试盒固件工程 `lower_board/stm32g431/` 与 `main/lissajous_ui.c`。

---

## 1. 硬件引脚映射（同一套 PCB）

| 端口 | DB15 引脚 | MCU 引脚 | 器件路径 | 功能 |
| :--- | :--- | :--- | :--- | :--- |
| **J1 输入** | 14 / 6 | `PA0 / PA1` | THS4521 U2 (G=3×) → ADC1 | `SIN+ / SIN-` |
| **J1 输入** | 13 / 5 | `PA6 / PA7` | THS4521 U3 (G=3×) → ADC2 | `COS+ / COS-` |
| **J1 输入** | 12 / 4 | `PB0` (EXTI0) | AM26LV32E Ch4 (上升沿) | `Z+ / Z-` 零位 |
| **J1 输入** | 11 / 10 | `PB13 / PB14` | 上拉+分压 | `P / Q` 限位 |
| **J3 输出** | 14 / 6 | `PA4` (`DAC1_CH1` / GPIO) | R55(1k)/C30(10nF) → THS4521 U4 | **`A+ / A-`** 差分 TTL |
| **J3 输出** | 13 / 5 | `PA5` (`DAC1_CH2` / GPIO) | R62(1k)/C31(10nF) → THS4521 U5 | **`B+ / B-`** 差分 TTL |
| **J3 输出** | 12 / 4 | `PA3` (GPIO_PP) | MAX485ESA U20 | **`Z+ / Z-`** 5V RS-422 |
| **J3 输出** | 11 / 10 | `PC14 / PC15` | 2N7002DW Q2 | `P / Q` 开漏转发 |
| **供电控制** | J1/J3 7,8 | `PB4` / `PA2` (`PB5` 常关) | TPS2051B (`PB12` 过流 FLT) | J1 / J3 5V 使能 |
| **预留** | `J_I2C` | `PA8 / PA9 / PA10` | 高阻态（不驱动） | 保留给 I2C 总线 |

### J3 驱动模式与带宽说明

| 模式 | 命令 | 电气特性 | 适用场景 | 推荐 `TMIN` |
| :--- | :--- | :--- | :--- | :--- |
| **`GPIO`（默认）** | `DRIVE GPIO` | `PA4/PA5` 推挽 `0V / 3.3V`（±20 mA 对称驱动），消除 DAC 底轨下降沿斜坡；单条 `GPIOA->BSRR` 原子同步翻转；换向自动驻留 `>= 2×TMIN` 消除窄脉冲 | 原装 PCB 边沿对称锐利（~2.5 µs）；拆掉 `C30/C31` 后可达 ~30 ns 边沿 / >125 kHz A/B | `10 us`（拆电容后可设为 `2 us`） |
| **`DAC`（备选）** | `DRIVE DAC` | `PA4/PA5` 线性区对称 `0.19V / 2.25V`（含 `-57` 零偏修正），避免底轨饱和 | 需较小摆幅且低频测试时 | `12 us`（最高 `83.3 kEdges/s` ≈ `20.8 kHz` A/B） |

---

## 2. Flash 分区（兼容现有 USB Bootloader）

| 地址范围 | 大小 | 页号 | 用途 |
| :--- | :--- | :--- | :--- |
| `0x08000000 - 0x08003FFF` | 16 KB | 0..7 | 现有 USB CDC Bootloader（禁止修改） |
| **`0x08004000 - 0x0801E7FF`** | **106 KB** | **8..60** | **本工程固件区（`SCB->VTOR = 0x08004000`）** |
| `0x0801E800 - 0x0801EFFF` | 2 KB | 61 | 本工程配置与李萨如矫正参数 NV 页（CRC32） |
| `0x0801F000 - 0x0801F7FF` | 2 KB | 62 | 原调试盒 `KS_PROV_BASE`（本工程永不触碰） |
| `0x0801F800 - 0x0801FFFF` | 2 KB | 63 | 原调试盒 `KS_META_BASE`（本工程永不触碰） |

---

## 3. 李萨如 5 参数矫正算法

设原始采样信号为：
$$S_{\text{raw}} = o_s + A_s \sin\theta,\qquad C_{\text{raw}} = o_c + A_c \cos(\theta + \delta)$$

实时 Q14 定点逆变换（ISR 内运行）：
$$s_{\text{cal}} = \frac{(S_{\text{raw}} - o_s) \cdot G_s}{2^{14}},\qquad c_{\text{cal}} = \frac{(C_{\text{raw}} - o_c) \cdot G_c + s_{\text{cal}} \cdot K_\phi}{2^{14}}$$

其中 $G_s = \frac{4096}{A_s}\cdot 2^{14}$，$G_c = \frac{4096}{A_c\cos\delta}\cdot 2^{14}$，$K_\phi = \tan\delta\cdot 2^{14}$。首次收满 32 扇区后立即锁定，后续每 64 次扇区更新做 `0.25 / 0.75` 平滑收敛，避免相位跳变。

---

## 4. USB 2.0 CDC 串口监控与调参命令

通过顶部 USB-C 连接电脑，使用任意串口终端（波特率随意，115200 即可，换行 `\r\n`）发送：

| 命令 | 说明 |
| :--- | :--- |
| `HELP` / `?` | 查看命令帮助 |
| `STAT` | 打印模式、信号、矫正参数（偏置/增益/相位误差/RMS 残差）、输出计数、滞后、速度、零位与故障 |
| `STREAM ON [ms]` / `STREAM OFF` | 启停周期性 CSV 数据流（默认 100 ms） |
| `CAL AUTO \| FREEZE \| BYPASS \| RESET` | 控制在线矫正器（自动跟踪 / 冻结 / 旁路 / 重置） |
| `DRIVE DAC \| GPIO` | 在线切换 J3 `PA4/PA5` 驱动模式 |
| `TMIN <2..200>` | 设置最小输出边沿间隔（µs，默认 `10`；换向同通道最小脉宽 `>= 2×TMIN` = `20 us`） |
| `HYST <0..120>` | 设置防抖迟滞死区（1/256 边沿，默认 `90` ≈ 0.35 边沿） |
| `ZWIDTH <1..4>` | 设置 J3 `Z` 脉冲宽度（正交计数个数，默认 `1`） |
| `ZMODE HEAD \| CYCLE` | 设置 `Z` 输出源：`CYCLE`（默认）为每 1 个 1Vpp 周期（4000 边沿）精确对齐 `A=1, B=1` 输出 1 个 `Z` 脉冲便于示波器对齐；`HEAD` 为透传 J1 读头物理零位 |
| `DIR <0\|1>` | 正/反计数方向 |
| `LOS <100..4000>` | 设置丢信号（LOS）最小半径阈值（ADC 计数，默认 `400`） |
| `LPF <0..6>` | 设置原始 SIN/COS 定点 EMA 低通滤波阶数（`0`=关闭，默认 `4`≈1/16 ≈1 kHz 截止） |
| `STILL <0..32>` | 设置自适应静止锁死区（边沿数，默认 `8` ≈ `±40 nm`，`0`=关闭；静止 `200 ms` 自动锁零输出避免换向顶点误锁，移动超出立即解锁） |
| `ZERO` | 同步清零目标/发出/自解码/J2 硬件回环计数、非法跳变、Z 计数与峰值滞后/超速标志 |
| `PWR ON \| OFF` | 开关 J1+J3 5V 供电（`PWR ON` 可清除过流锁存） |
| `SAVE` | 将当前配置与矫正参数保存到 Flash 第 61 页（`0x0801E800`） |
| `BOOT` | 安全断电并重启进入 USB Bootloader（`0x08000000`） |

### 配套原生桌面计数调试上位机 & J2 硬件回环校验

- 双击启动：[tools/启动1000倍细分计数上位机.bat](tools/启动1000倍细分计数上位机.bat)（源码 [tools/interp1000_monitor.py](tools/interp1000_monitor.py)，纯 Tkinter + PySerial 原生桌面窗口，关闭自动断开串口）。
- 功能：自动识别 `COM` 口、超大实时 Count / 位移（`µm` / `mm`）/ 周期数显示、**一键置零（`Space` 快捷键）**、四路计数对比（`Target / Emitted / Self-Dec / J2 TIM2` + 非法跳变检测）、实时李萨如圆对比、计数/速度趋势波形、在线调参/保存 Flash 与 CSV 导出。
- **J2 硬件回环接线（可选，用于实测 J3 差分输出是否丢步）**：将 J3 输出接到 J2 输入（Pin 14↔14 `A+`、6↔6 `A-`、13↔13 `B+`、5↔5 `B-`、12↔12 `Z+`、4↔4 `Z-`；**切勿接 Pin 7/8 5V**，`EN_J2_5V` 常关）。固件自动启用 `TIM2` 32 位 4× 编码器（已补偿 PCB `U7 Ch2` 反相）和 `TIM4_CH4` 零位捕获，上位机直接对比 `Emit - J2` 差值。

---

## 5. 编译与单元测试

### PC C++17 仿真单元测试（MinGW GCC）

```powershell
C:\msys64\ucrt64\bin\g++.exe -std=c++17 -O2 -Wall -Wextra -Werror `
  -I"lower_board\stm32g431_interp1000\app" `
  "lower_board\stm32g431_interp1000\app\interp_engine.cpp" `
  "lower_board\stm32g431_interp1000\tests\test_interp1000.cpp" `
  -o "lower_board\stm32g431_interp1000\tests\test_interp1000.exe"
.\lower_board\stm32g431_interp1000\tests\test_interp1000.exe
```

### Keil MDK 编译（ARMCLANG V6.19）

```powershell
D:\Keil_v5\UV4\UV4.exe -b "lower_board\stm32g431_interp1000\mdk\stm32g431_interp1000.uvprojx" `
  -j0 -o "lower_board\stm32g431_interp1000\mdk\build.log"
```

编译产物位于 `mdk\Objects\stm32g431_interp1000.{axf,hex,bin}`。如需经现有 Bootloader OTA 烧录，请使用 `tools/ks_sec_tool.py` 对 `.bin` 签名（基址 `0x08004000`）；也可通过 DAPLink/ST-Link 直接烧录 `0x08004000`（并确保 Bootloader 或调试器跳转到 `0x08004000`）。
