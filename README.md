# ROBOMASTER:麦克纳姆轮双C板角度跟随

![动漫风麦克纳姆轮底盘。车板用胶带贴在黑色底盘平面上，与电池分开。手板放在地面。](assets/mecanum-anime-cover-tape-mount.png)

## 示例视频

[打开或下载示例视频（MP4，约 4 MB）](assets/demo.mp4?raw=true)

车板用胶带贴牢在麦克纳姆轮底盘的任一平整表面，手板放在地面。启动跟随后，转动手板，底盘跟随它的航向变化。电脑运行 R13 面板，经蓝牙串口读取两块板的角度和状态。

`STM32F407` · `1048 固件` · `R13 Windows 面板`

## 硬件与接线

![系统连接示意图。车板通过 CAN2 给手板供电并交换数据，控制四轮底盘，并通过 UART2 接蓝牙模块。](assets/project-overview.png)

需要两块 RoboMaster C 型开发板、一套麦克纳姆轮底盘、4 个 M3508 电机、4 个 C620 电调、中心板、电源、串口蓝牙模块和若干 CAN 线。

| 车板端口 | 接到哪里 |
| --- | --- |
| `CAN1` | 四个 C620 电调的 CAN 总线，每个电调带一台 M3508 电机 |
| `CAN2` | 手板 `CAN2`，四芯直连，同时给手板供电，通信速率为 `1 Mbit/s` |
| `UART2` | 串口蓝牙模块，四线接法见下方 |

**本项目的 CAN2 四针都要接。** 按接口标识逐针直连 `5V ↔ 5V`、`GND ↔ GND`、`CANH ↔ CANH`、`CANL ↔ CANL`。手板从车板的 CAN2 取电，漏接 `5V` 或 `GND` 就无法上电。 [C 型开发板 CAN 引脚](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=14)

手板已上电但通信间歇中断时，可断电检查 CAN 线序和终端电阻。标准 CAN 总线每端为 120 Ω，检查时把设备内置的终端也算进去。 [TI CAN 物理层说明](https://www.ti.com/lit/an/slla270/slla270.pdf)

按实拍图的俯视方向，四个 C620 电调的 ID 如下。

| 左侧 | 右侧 |
| --- | --- |
| 左上 **1** | 右上 **2** |
| 左下 **3** | 右下 **4** |

### UART2 与蓝牙模块

| 模块正面 | 模块背面与引脚丝印 |
| --- | --- |
| ![串口蓝牙模块正面](assets/bluetooth-front.jpg) | ![串口蓝牙模块背面，标有 STATE、RXD、TXD、GND、VCC 和 KEY](assets/bluetooth-back.jpg) |

使用车板外壳标着 **UART2** 的四针接口，它对应 STM32 的 `USART1`。按接口的 Pin 1 标记确认编号，信号线交叉接，地线共地。 [RoboMaster C 型开发板用户手册，第 11 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=13)

| 车板 UART2 | 蓝牙模块 |
| --- | --- |
| Pin 1 `RXD` | `TXD` |
| Pin 2 `TXD` | `RXD` |
| Pin 3 `GND` | `GND` |
| Pin 4 `5V` | `VCC`（图中模块背面标示供电范围为 3.2–6 V） |

蓝牙模块的 `STATE` 和 `KEY` 留空。换用主从一体模块时，确认它能在 Windows 上提供可用的 COM 口，按模块规格核对供电和信号电平，并将模块 UART 设为随包固件使用的 **9600 / 8N1**。

## 快速开始

### 1. 烧录两块 C 板

固件版本为 **1048**，能力号 **104801**，普通加速度确认窗口为 **20 ms**。两块板各自烧录对应的固件。

| 板卡 | 功能 | 可直接烧录的固件 | Keil 目标 |
| --- | --- | --- | --- |
| 手板 | 提供目标航向 | [Follow_Handheld.hex](firmware/Follow_Handheld.hex) | `Follow_Handheld` |
| 车板 | 控制底盘跟随及回传状态 | [Follow_Chassis.hex](firmware/Follow_Chassis.hex) | `Follow_Chassis` |

**用 STM32CubeProgrammer 烧录**：用 ST-LINK 通过 SWD 连接待烧录的板卡，打开表中对应的 HEX，下载并校验。

**用 Keil µVision 烧录**：打开 [MDK-ARM/DBUS.uvprojx](MDK-ARM/DBUS.uvprojx)，从工具栏下拉框选择车板 `Follow_Chassis` 或手板 `Follow_Handheld`，编译所选目标。用 ST-LINK 通过 SWD 连接对应板卡，在 **Options for Target → Debug** 选择 **ST-Link Debugger**，并在 **Flash Download** 设置中选择 STM32F4 的 1 MB Flash 算法。点击工具栏的 **LOAD**（或 **Flash → Download**）下载，再换另一块板和对应目标重复操作。 [Keil Flash 下载说明](https://www.keil.com/support/man/docs/uv4cl/uv4cl_flash_programming.htm)

![Keil µVision 工具栏。下拉框可切换 Follow_Chassis 和 Follow_Handheld，左侧是 LOAD 下载按钮。](assets/keil-flash-targets.png)

### 2. 连接并打开面板

1. 在 Windows 上安装带 Tcl/Tk 的 Python 3.10 或更新版本。串口库随项目提供。
2. 按上方接线表连接，电脑与车板的蓝牙模块配对。
3. 双击 [唯一面板.bat](唯一面板.bat)，选择蓝牙串口的实际 COM 口并点击 **连接**。串口参数为 `9600 / 8N1`。
4. 把两块板放平并保持静止，选择 **DRY（不驱动电机）**，点击 **一键准备（不启动）**，核对两板版本和角度回读。

### 3. 首次试车

先做小角度 DRY 短测。确认回读后，把底盘稳固架空，先用 **SINGLE** 逐个核对电调 ID 对应的轮位和方向，再做 **ALL（四轮架空）**，验证正反向跟随与 **STOP**。这些检查完成后，再在空旷平地做低速短测。固定 CAN 线和电源线，留出转动余量。

面板可以通过 **STOP**、空格或 Esc 发送停止指令。测试时确保电调电源可随手切断，发出停止指令后观察车轮是否停转，未停转就切断电调电源。

面板设置和采样记录会写入项目目录下的 `data/`。

## 常见问题

| 现象 | 先检查 |
| --- | --- |
| 蓝牙已配对，面板没有可选 COM 口 | 在 Windows 设备管理器确认出现蓝牙串口，并确认模块支持 Windows 虚拟串口 |
| 面板打开了 COM 口，车板没有回读 | 核对所选 COM 口、UART2 的 TX/RX 交叉接线、共地和 `9600 / 8N1` |
| 车板有回读，手板没有回读 | 先检查 CAN2 的 `5V` 和 `GND` 是否让手板上电，再检查 `CANH`、`CANL` 和手板固件角色 |
| 轮位或跟随方向不对 | 先停止，在架空状态检查 C620 的 ID、轮组安装方向和两块 C 板的朝向 |

## 从源码编译

打开 [MDK-ARM/DBUS.uvprojx](MDK-ARM/DBUS.uvprojx)。工程使用 ARM Compiler 5.06 update 7、`Keil.STM32F4xx_DFP.2.17.1` 和 `ARM.CMSIS.4.5.0`。按板卡角色选目标并编译，生成的 HEX 位于 `MDK-ARM/<目标名>/`。

## 代码结构

| 目录 | 内容 |
| --- | --- |
| `application/` | 航向估计、角度跟随、控制逻辑 |
| `boards/`、`Src/`、`Inc/` | 板级支持、外设初始化与固件入口 |
| `Keyboard/` | R13 面板及串口、采样依赖 |
| `firmware/` | 1048 车板与手板烧录文件 |

第三方组件沿用各自版权和许可证声明。 [CMSIS 许可证](Drivers/CMSIS/LICENSE.txt) · [pySerial 许可证](Keyboard/vendor/LICENSE.txt)
