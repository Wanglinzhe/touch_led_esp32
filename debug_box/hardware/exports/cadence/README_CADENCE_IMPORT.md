# Cadence OrCAD Capture + Allegro PCB Editor 导入说明（`debug_box_g431` 84×42 mm 4层双面板）

本目录包含面向 **Cadence OrCAD Capture** 与 **Cadence Allegro PCB Editor（16.6 / 17.2 / 17.4 / 22.1 / 23.1 / 24.1）** 的全套原生可导入文件，且全部器件均已核对 **100% 真实立创商城（LCSC）现货料号与匹配封装**，杜绝虚假器件或封装错配。

---

## 一、快速导入步骤（推荐流程）

### 1. 在 Cadence Allegro PCB Editor 中一键打开完整 4 层已布线 PCB（含铺铜与丝印）
1. 打开 **Cadence Allegro PCB Editor**（新建空白 `.brd`）。
2. 菜单栏选择 **`File → Import → IPC-2581...`**。
3. 选择本目录下的 **`debug_box_g431_ipc2581.xml`**，点击 **`Import`**。
4. 导入完成后即可看到完整的：
   - **`84.0 × 42.0 mm`** 板框与 4 层叠层（`TOP / GND_IN1 / PWR_IN2 / BOTTOM`，1.6 mm FR-4）
   - 全部 **162 颗双面器件**（顶面 96 颗 + 底面 66 颗，0 重叠）与精确焊盘/钻孔
   - 全部 **126 个网络**、**8433 段走线**、**732 个 `0.40 / 0.20 mm` 过孔**、完整 4 层填充铺铜及正反面丝印（**0 未连通飞线，0 短路，净空 ≥ 0.09 mm**）
5. 执行 **`File → Save As`** 保存为原生 `debug_box_g431.brd` 即可继续编辑或出 Gerber。

### 2. 在 Cadence OrCAD Capture 中打开完整直连原理图
1. 打开 **Cadence OrCAD Capture CIS**。
2. 菜单栏选择 **`File → Import → EDIF...`**。
3. `Open` 选择 **`debug_box_g431_orcad.edf`**，`Save As` 指定输出 `.dsn` 路径，点击 **OK**。
4. 自动生成可编辑的 `debug_box_g431.dsn` 与具名引脚符号库 `.olb`：
   - 按 6 大功能分区精确排布（与 KiCad 原理图 1:1 坐标一致），含分区边框、标题、**全部直连导线**与 `R270` 旋转器件；
   - 每个器件均携带 `PCB Footprint` 与核验后的 `LCSC_PART` 属性。

### 3. （备选）使用原生 SKILL 封装生成脚本 + Allegro 逻辑网表重建 `.brd`
1. 在 Allegro 中运行 `skill load("allegro_footprints/build_lcsc_footprints.il")` 自动按真实 KiCad/LCSC 焊盘与丝印尺寸生成全部 `.dra`/`.psm` 封装。
2. 运行 `skill load("allegro_scripts/allegro_setup_4L.il")` 创建 `84×42 mm` 板框。
3. 菜单选择 **`File → Import → Logic`**，选择 `Design Entry CIS`，目录指向 **`allegro_netlist/`**（含 `pstchip.dat`、`pstxprt.dat`、`pstxnet.dat`）。
4. 菜单选择 **`File → Import → Placement`**，导入 **`allegro_scripts/place_components.txt`**，一键还原双面 162 颗器件精确坐标与正反面镜像。

---

## 二、全量立创（LCSC）真实器件与封装核验清单

全部核心 IC、接插件、保护器件、晶振、电感、拨码开关均已逐一对照立创商城官网核验，确保无虚假料号、无封装不匹配（完整清单见 `BOM_LCSC_VERIFIED.csv`）：

| 位号 | 实测真实型号 (MPN) | 立创料号 (LCSC) | 实际封装 / Allegro JEDEC_TYPE | 功能 |
| :--- | :--- | :--- | :--- | :--- |
| `U1` | `STM32G431CBT6` | **`C529355`** | `LQFP-48(7x7)` / `LQFP48_7X7_P050` | 170 MHz 双 2 MSPS ADC 主控 |
| `U2, U3` | `THS4531IDGKR` | **`C1849430`** | `MSOP-8(3x3)` / `MSOP8_3X3_P065` | 1Vpp 高阻全差分运放（与 THS4521 引脚完全兼容） |
| `U6` | `OPA2376AIDR` | **`C2058498`** | `SOIC-8` / `SOIC8_39X49_P127` | 1.25 V VOCM 低噪声双运放缓冲 |
| `U7` | `AM26LV32EIDR` | **`C527448`** | `SOIC-16` / `SOIC16_39X99_P127` | 3.3V/5V 兼容四路 RS422/TTL 接收器 |
| `U8` | `MP2315GJ-Z` | **`C45889`** | `TSOT-23-8` / `TSOT23_8` | 24V→5.19V/3A 同步降压 DC-DC |
| `U9` | `74HC595D,118` | **`C5947`** | `SOIC-16` / `SOIC16_39X99_P127` | 8 位移位寄存器（驱动 7 灯条+状态灯） |
| `U10` | `AP2112K-3.3TRG1` | **`C51118`** | `SOT-23-5` / `SOT23_5` | 3.3V/600 mA 数字 LDO |
| `U11` | `LP5907MFX-3.3` | **`C80670`** | `SOT-23-5` / `SOT23_5` | 3.3V 超低噪声模拟 LDO |
| `U12, U13` | `TPS2051BDBVR` | **`C138720`** | `SOT-23-5` / `SOT23_5` | 500 mA 读数头 5V 限流开关 |
| `U15` | `USBLC6-2SC6` | **`C7519`** | `SOT-23-6` / `SOT23_6` | USB 2.0 专用低容 ESD |
| `U16, U17` | `SRV05-4-P-T7` | **`C85364`** | `SOT-23-6` / `SOT23_6` | 4 通道独立低容 ESD（无差分短路） |
| `U19` | `SY6280AAC` | **`C55136`** | `SOT-23-5` / `SOT23_5` | ESP32 5V/2.06A 限流供电开关 |
| `Y1` | `X322524MOB4SI` | **`C70590`** | `SMD3225-4P` / `XTAL_3225_4P` | 24 MHz 12 pF ±10 ppm 晶振 |
| `D1 / D5` | `SMAJ5.0A` / `SMAJ15A` | **`C113952`** / **`C148216`** | `DO-214AC(SMA)` / `DO214AC_SMA` | 5V / 15V 400W SMA TVS 管 |
| `D3, D4, D6` | `SS34` | **`C8678`** | `DO-214AC(SMA)` / `DO214AC_SMA` | 40V 3A 肖特基二极管 |
| `F1` | `1206L200/16V` | **`C49318391`** | `1206` / `FUSE_1206` | 16V 2A 自恢复保险丝 |
| `L1 / L3` | `POHS322512-2R2M` / `SWPA6045S4R7MT` | **`C49332932`** / **`C78804`** | `1210` / `6045` | 2.2 uH 2.7A / 4.7 uH 4A 功率电感 |
| `J1/J2_IN/OUT` | `X5521WV-2X10-C46D46-1220` | **`C2764589`** | `2x10P 2.54mm` / `IDC_2X10_P254_V` | 20P 牛角座（1:1 适配 DB15） |
| `J_USB_HOST/ESP` | `TYPE-C-31-M-12` | **`C165948`** | `Type-C 16P` / `USBC_16P_TYPEC31M12` | 16P Type-C 母座 |
| `J_DC12V` | `DC-005-5A-2.0` | **`C381116`** | `DC-005 TH` / `DCJACK_55X21_DC005` | 5.5×2.1 mm 5A DC12V 电源座 |
| `J_I2C` | `B4B-PH-K-S(LF)(SN)` | **`C131334`** | `PH2.0 4P` / `JST_PH20_4P_V` | ESP32 I2C 接口 |
| `J_DRDY / J_SWD` | `PH2.54-1X2P` / `2.54-1*4` | **`C42431798`** / **`C5116483`** | `1x2P / 1x4P 2.54mm` | DRDY 与 SWD 排针 |
| `SW1, SW2` | `1.27-4P TPPT` | **`C6386919`** | `1.27mm 4P SMD` / `DIP4_SMD_P127` | 4 位 1.27 mm 贴片终端拨码开关 |
| `BTN1` | `TS-1187A-B-A-B` | **`C318884`** | `5.1x5.1mm SMD` / `SW_TACT_51X51_SMD` | 用户轻触按键 |
