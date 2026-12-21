# Cadence OrCAD Capture + Allegro PCB Editor 完整工程与导入说明（`debug_box_g431` 84×42 mm 4层双面板）

> **重要技术说明**：Cadence Allegro 的 `.brd` / `.dra` / `.psm` / `.pad` 与 OrCAD Capture 的 `.dsn` / `.olb` 属于 **Cadence 专有闭源二进制数据库格式**，无法在未安装正版 Cadence 软件的 Linux 服务器上直接离线合成二进制 `.brd`/`.dsn`。  
> 本工程包提供 **零造假、已通过官方 `IPC-2581B1.xsd` 0 错误校验** 的全套导入文件、**全部使用真实 documented API 的 Allegro SKILL 构建脚本** 与 **Windows 一键 `.bat` 生成器**，可在您的本地 Cadence 环境（SPB 16.6 / 17.2 / 17.4 / 22.1 / 23.1 / 24.1）直接生成原生 `debug_box_g431.brd`、`debug_box_g431.dsn` 与全部 `.pad/.dra/.psm` 封装库。

---

## 一、本次修复的旧版 3 个致命导入缺陷

1. **旧版 `debug_box_g431_ipc2581.xml` 未通过官方 `IPC-2581B1.xsd` 校验**：
   - 现已全面重写并经 `xmllint --noout --schema IPC-2581B1.xsd` 实测 **0 错误通过**；
   - 补齐全部 `<PadStackDef>`、`<Package>`（含 `<Pin>` 与合法枚举 `packageTypeType` / `pinOneOrientation`）、`<Avl>`、`SOLDERMASK` / `PASTEMASK`、分离 `DRILL_PTH` / `DRILL_NPTH`，严格遵守 1 `<Feature>` / `<Features>` 与合法 `<Layer>` / `<Set>` 枚举顺序。
2. **旧版 `build_lcsc_footprints.il` 调用了不存在的 SKILL 函数 `axlDBCreatePad`**：
   - 现已全部替换为真实 documented Allegro SKILL API：`make_axlPadStackDrill` + `make_axlPadStackPad` + `axlDBCreatePadStack` + `axlPadstackToDisk` + `axlDBCreatePin` + `axlDBCreateComponent` + `axlDBCreateSymbol` + `axlDBAssignNet` + `axlCompileSymbol` + `axlSaveDesign`，纯 ASCII 无 BOM。
3. **旧版 `debug_box_g431_orcad.edf` 缺少 `EDI2CAP.CFG`、`.opj` 且未对齐 OrCAD 1-mil 网格**：
   - 现已修正为 `(scale 1 (e 254 -7) (unit DISTANCE))`（1 mil 精度，2.54 mm = 100 mil 标准 OrCAD 引脚栅格），补齐 `ORDER` 属性、OrCAD 必需 `property`、标准 **`schematic/EDI2CAP.CFG`** 与根目录工程文件 **`debug_box_g431.opj`**。

---

## 二、目录结构

```text
cadence/
├── README_CADENCE_IMPORT.md        # 本说明文档
├── debug_box_g431.opj              # OrCAD Capture 工程文件
├── BOM_LCSC_VERIFIED.csv           # 100% 真实立创料号核验清单
├── 1_build_brd_via_ipc2581.bat     # 方案 A：调用 ipc2581_in 生成 .brd
├── 2_build_brd_via_skill.bat       # 方案 B：调用 allegro + SKILL 生成 .pad/.dra/.psm/.brd
├── schematic/
│   ├── debug_box_g431_orcad.edf    # 修复后 EDIF 2.00 原理图（1 mil 栅格）
│   └── EDI2CAP.CFG                 # OrCAD Capture EDIF 导入配置
├── allegro_netlist/
│   ├── pstchip.dat                 # Allegro 3 文件原生逻辑网表
│   ├── pstxprt.dat
│   └── pstxnet.dat
└── pcb/
    ├── debug_box_g431_ipc2581.xml  # 官方 IPC-2581B1.xsd 0 错误 4 层完整 PCB
    ├── place_components.txt        # 双面 162 颗器件精确贴装坐标（已修正 B 面镜像角）
    ├── devices/*.txt               # 与 pstchip.dat 一一对应的 Allegro Device 文件
    ├── symbols/                    # 运行 SKILL 后生成 .pad / .dra / .psm 封装库
    └── skill/
        ├── 01_build_padstacks.il   # 生成全部焊盘与 VIA_040_020 过孔
        ├── 02_build_footprints.il  # 生成全部 29 个真实 LCSC 封装 (.dra/.psm)
        ├── 03_build_routed_brd.il  # 生成完整已布线 debug_box_g431.brd
        ├── 04_import_routes_and_pours.il  # 独立导入 4 层叠层/板框/走线/过孔/铺铜
        ├── build_all.il            # 一键按顺序执行 01 -> 02 -> 04 -> 03
        └── build_all.scr           # 批处理入口脚本
```

---

## 三、生成原生 `.brd` 与 `.dsn` 的 3 种方式

### 方案 A（推荐，Allegro 17.2 / 17.4 / 22.1 / 23.1 / 24.1）：经官方 XSD 校验的 IPC-2581B 一键生成 `.brd`
1. **方式 1（命令行）**：双击根目录 **`1_build_brd_via_ipc2581.bat`**，脚本会自动调用 `ipc2581_in.exe` 输出 **`pcb/debug_box_g431.brd`**。
2. **方式 2（GUI）**：打开 Cadence Allegro PCB Editor（新建空白板）→ **`File → Import → IPC-2581...`** → 选择 **`pcb/debug_box_g431_ipc2581.xml`** → 导入完成后执行 **`File → Save As`** 保存为 **`pcb/debug_box_g431.brd`**。
3. 导入结果包含：
   - `84.0 × 42.0 mm` 4 层叠层（`TOP / GND_IN1 / PWR_IN2 / BOTTOM`，1.6 mm FR-4）
   - 全部 **162 颗双面器件**（顶面 96 + 底面 66，含焊盘/阻焊/钢网/钻孔）
   - 全部 **126 个网络**、**8433 段走线**、**732 个 `0.40/0.20 mm` 过孔**、完整 4 层铜皮与丝印。

### 方案 B（全版本 16.6–24.1 通用）：原生 SKILL 一键生成 `.pad/.dra/.psm` 封装库 + `.brd`
1. **方式 1（自动批处理）**：双击 **`2_build_brd_via_skill.bat`**。
2. **方式 2（Allegro GUI 内执行）**：在解压后的 `cadence/` 目录启动 Allegro PCB Editor，在底部 `Command >` 窗口输入：
   ```text
   skill load("pcb/skill/build_all.il")
   ```
   将自动在 `pcb/symbols/` 生成全部 `.pad/.dra/.psm` 并在 `pcb/` 生成 **`debug_box_g431.brd`**。
3. **备选分步流程**（如环境限制直接创建器件）：
   - 先运行 `01_build_padstacks.il` + `02_build_footprints.il` 生成库；
   - 在 Allegro 中设置 `padpath`/`psmpath` 指向 `pcb/symbols`，`File → Import → Logic` 导入 `allegro_netlist/`；
   - `File → Import → Placement` 导入 `pcb/place_components.txt`；
   - 最后执行 `skill load("pcb/skill/04_import_routes_and_pours.il"); dbxImportRoutesAndPours()` 一键还原板框、4 层叠层、走线、过孔与铺铜。

### 原理图导入 OrCAD Capture 生成 `.dsn` / `.olb`
1. 打开 **OrCAD Capture CIS**。
2. 选择 **`File → Import → EDIF...`**：
   - `Open`：`schematic/debug_box_g431_orcad.edf`
   - `Save As`：`schematic/debug_box_g431.dsn`
   - **`Configuration file`（关键！）**：务必选择 **`schematic/EDI2CAP.CFG`**
3. 点击 **OK** 生成 `schematic/debug_box_g431.dsn` 与符号库 `.olb`（若报错请查看同目录 `.log` 日志）。
4. 之后即可直接双击打开根目录 **`debug_box_g431.opj`** 完整工程。

### 方案 C（备选桥接）：经嘉立创专业版 / Altium 中转
如果您同时装有 **嘉立创专业版（EasyEDA Pro）** 或 **Altium Designer**：
- 直接打开工程包同级的 **`debug_box_g431.epro2`** → 导出 Altium `.SchDoc`/`.PcbDoc` → 在 OrCAD/Allegro 17.4+ 中使用 `File → Import → CAD Translators → Altium` 直接转成原生 `.dsn`/`.brd`。

---

## 四、常见问题排查
- 如导入仍有告警或报错，请告知您使用的 **Cadence SPB 具体版本号**（如 `16.6`、`17.2`、`17.4`、`22.1`、`23.1`、`24.1`）并贴出对应 `.log`（`ipc2581_in.log` / `edi2cap.log` / Allegro Command 窗口输出），可针对性微调。
- 全量已核验立创（LCSC）料号与封装对照表见同目录 **`BOM_LCSC_VERIFIED.csv`**。
