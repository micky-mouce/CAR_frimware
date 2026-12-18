# ROS 运动版源码（2026-12-08）

已增加纯 ROS 运动输入，复用原手柄版运动学、平滑及标定PI。
默认 `make -C CAR/official_c30d` 生成 `official_c30d/build-ros/C30D_R3_official.bin`。
已编译、模拟联调、烧录及Flash回读校验，**实机已切换到ROS版**。
平移加速度上限0.30m/s²、旋转0.80rad/s²，四轮PI参数保持悬空标定值。已完成比赛场地10段低速落地测试，用户确认整体平顺；
测试覆盖前后0.05/0.10/0.15m/s、横移0.10m/s、旋转0.30rad/s的正反向。
最大稳态平均轮速偏差4.625mm/s，小轮速旋转及横移仍有瞬态超调；
未验证0.5m/s、组合运动或长时间运行。报告见 `diagnostics/20261208-ground/ground-summary.json`。
接上位机使用串口1和相邻ros2_ws的 `ros_bridge` 节点。
详见 [固件说明](official_c30d/README.md) 和 [ROS启动说明](../ros2_ws/README.md)。

2026-12-08已补充累计编码器反馈和ICM20948陀螺仪反馈，完成无横移往返：
前进、90°转向、前进到棋子区前方，再按原路转向和倒车返回。用户确认“基本可以”。
横移跑偏按用户要求搁置，未宣称修复。当前任务程序为相邻ros2_ws的
`tools/run_turn_drive_route.py`；数值返回误差仅为编码器+陀螺仪估计，未独立测量实地精度。

以下为此前实机与历史记录，涉及默认构建的旧描述以本节为准。

# 当前：R3 麦轮 PS2 手柄 + 标定控制器（2026-12-04，架空复测通过）

已把 `d9331d3` 标定的四轮独立 PI、正反转前馈、电机起步及维持补偿接回 PS2。用户反馈卡顿后，已按调参前 b9b32de 恢复 PS2 直接输入、速度生成及平滑函数、任务优先级和显示频率，撤销额外滤波、按键消抖和模式重配，保留标定轮速控制器。随后实机抓到 WHY=7，确认仍残留单帧超速锁定；现已移除 PS2 中该判断，并保护GPIO通信事务不被任务切换打断。实机进一步发现控制间隔波动，现将手柄轮询与10ms控制采样错开，轮速任务使用标定时优先级5。仍使用 PC0/PC1/PC2/PC3，60000 计数/圈，最高目标轮速 0.5 m/s。

上电等待 10 秒，手柄保持开机并使用模拟模式；摇杆回中，打开 Motor 后按 START 解锁。左摇杆前后/横移，右摇杆旋转；回中停止驱动，SELECT 停车。Motor 关闭或手柄应答无效后需重新解锁。

最终120秒PS2运动复测通过，用户确认“这次正常了”：无掉使能、无效帧0，控制周期采样全部10ms，60000计数及0.5m/s上限保持。前推目标500mm/s时末帧四轮实测均501mm/s。详见 official_c30d/README.md 及 diagnostics/20261204-disarm/retest-report.json。

默认构建 `make -C CAR/official_c30d`，产物 `official_c30d/build-ps2/C30D_R3_official.bin`。完整参数、操作及串口诊断说明见 [official_c30d/README.md](official_c30d/README.md)。原串口标定版仍可用 CONTROL_MODE=bench 构建。

以下均为先前固件的历史配置和标定记录。

# 当前：R3 麦轮串口架空标定版（2026-12-04）

已按四轮实测固化独立 PI、正反转前馈和起步/维持转动补偿。当前保留串口测试模式，手柄不控制运动；速度命令上限 0.5 m/s，每圈 60000 计数。30～500 mm/s 正反转稳态平均误差小于 1 mm/s，10～20 mm/s 仍有爬行，不属于稳定运行范围。四轮已停稳。

详细参数、控制命令、验证和恢复说明见 [official_c30d/README.md](official_c30d/README.md)，实机记录见 [标定报告](diagnostics/20261204-tuning/report.json)。

从工作区根目录可运行 `python3 CAR/Tools/bench_control.py` 只读状态，或显式加 `--speed 100 --seconds 3` 进行 0.1 m/s、3 秒限时测试。

以下均为先前固件的历史配置。

## 当前固件：官方 C30D 的 R3 GPIO PS2 适配版（2026-12-03）

按用户要求迁移到官方 FreeRTOS + 100 Hz 四轮 PI：60000 计数/圈、默认及目标轮速上限 0.5 m/s，PS2 使用 PC0/PC1/PC2/PC3。源码、构建和操作说明见 [official_c30d/README.md](official_c30d/README.md)。上电等待 10 秒，摇杆回中后打开 Motor 并按 START 解锁；SELECT 停车。当前官方版不用旧键盘串口协议，旧键盘服务已停止。迁移前恢复点为 Git `3685a0b`。

以下是先前自制固件的配置和历史记录。

# C30D 四全向轮底盘固件

## 当前显示与电压保护（2026-12-01）

纯 PS2 手柄版 OLED 第一行显示 `BATT xx.xxV`。PB0/ADC1 通道8，按配套原理图100k/10k分压、VDDA3.3V换算，50ms采样、1/4低通滤波，尚未经万用表校准。只接USB时观测约4.1V，不代表电池电压。UART1/3每200ms输出只读 `POWER` 诊断记录（电压毫伏、ADC原值、故障码、允许运动、PS2、Motor开关、PWM），不接收运动命令。

用户确认3S锂电池11.1V/充满12.6V，随后明确要求只做高压停车。低于11.1V只显示 `LOW BATT WARN`，不停车、不锁定（包括仅USB供电）；滤波电压高于13.0V时先禁止驱动，持续200ms后锁定 `HIGH VOLT STOP`。ADC超时、饱和或采样失效同样禁止驱动并锁定 `ADC FAULT STOP`。上电需先取得4次有效采样。锁定后电压恢复不能自动重启电机，需排查并完全重新上电，再松开按键重新使能。保护参数和锁定测试在 `Hardware/PowerGuard.*`、`Tests/test_power_guard.c`。

此功能仅停止电机驱动，不切断整板电源；没有电流、温度或单节电芯监测，不能代替短路保险、过流保护和电池BMS。不得通过给电池过充验证高压保护。手柄按键和四路双路编码器保持原设置。

## 当前实机：新板纯 PS2 手柄版（2026-12-01）

按用户要求已覆盖键盘固件，当前入口为 `User/mecanum_ps2_test.c`，不接收键盘/串口运动命令。轮位 A 左前、B 右前、C 左后、D 右后，X 麦轮；A/B 电气方向取反，C/D 保持。四路编码器恢复双路正交，定时采集累计计数（可通过调试符号 `mecanum_encoder` 查看），未使用 PID。手柄 CLK/CS/CMD/DAT 接 PC0/PC1/PC2/PC3，塔克转接板 VCC5V、GND共地。

Motor 开关打开后先松开全部按键，再按住 R2＋方向键控制前后横移，R2＋L1/R1 控制逆/顺时针旋转；R2＋三角/圆/方/叉分别驱动 A/B/C/D，额外 L2 反转单轮。松键、无效通信、硬件关闭停车；START/SELECT 停车并要求松键再运行。没有3秒时限，PWM上限1200，换向先停。OLED 显示 LINK OK/WAIT PS2 和四路逻辑PWM。

编译及下载使用显式文件参数，下载工具的默认文件仍保留键盘版：

```bash
make BUILD_DIR=build-mecanum MAIN_SOURCE=User/mecanum_ps2_test.c BINARY_NAME=C30D_mecanum_ps2_test EXTRA_DEFS=-DC30D_MECANUM_TEST
python3 Tools/serial_flash.py --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00 --baud 57600 --file build-mecanum/C30D_mecanum_ps2_test.bin --flash
```

下方键盘版与旧板章节为历史配置。

## 新开发板更新（2026-12-01）

用户更换了 C30D 新板，串口1为 `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00`。当前键盘版恢复 A/B/C/D 四路双路正交编码器，A 在停车、手拨和滑行时也能真实判向。`ENCODER_A_SINGLE_CHANNEL` 默认0，与麦轮构建宏分离；旧坏板单路补偿须显式传 `-DENCODER_A_SINGLE_CHANNEL=1` 才启用。轮位、A/B 电机取反、开环 PWM 和停车条件不变。下方旧坏板单路章节仅为历史说明。

## 当前实机：R3 X 型麦轮键盘控制（2026-11-30）

A 编码器软件绕过：用户确认 A0/PA15 完好、A1/PB3 损坏。启用 `C30D_MECANUM_TEST` 时，TIM2 改为 TI1 上升沿外部计数，完全不使用 CH2 判向；A 累计数符号由实际逻辑 PWM 指令推定，停车时丢弃方向未知的脉冲，换向前结算旧方向。A 计数为 1x，RPM 换算相对原 4x 补偿4倍；ENCODER_SIGN_A 不再用于此推定方向。B/C/D、旧全向轮构建保持原双路解码。计数不能代表手推、惯性或电机接反时的真实方向，也未恢复闭环控制。

已通过串口1写入 `User/mecanum_keyboard.c` 键盘版并校验，轮位 A 左前、B 右前、C 左后、D 右后，A/B 电气方向取反，C/D 保持。开环控制，无 PID，默认档位40对应 PWM600，上限1200。原 `TARGET_RPM` 协议字段在此版用于档位，不代表闭环目标 rpm；旧 `OMNI4` 报文标识仅为兼容窗口解析，轮速分配使用 X 麦轮模型。W/S 前后、A/D 横移、Q/E 旋转；松键/失焦/断连/硬件关闭停车，固件500ms指令超时停车，不设连续运行3秒限制。手柄总线保持初始化，但当前版本不接受手柄或单轮测试运动输入。

启动入口：`../ros2_ws/tools/start_local_keyboard.sh`。完整说明见 `../键盘控制与实时计数使用说明.md`。当前下载工具默认文件已切到本版。编译：

```bash
make BUILD_DIR=build-mecanum-keyboard MAIN_SOURCE=User/mecanum_keyboard.c BINARY_NAME=C30D_mecanum_keyboard EXTRA_DEFS=-DC30D_MECANUM_TEST
```

本次串口下载前两份一致的 sector0 备份在 `serial-backups/20261130-230055-228060/`，为前一版手柄测试固件的起始扇区。备份扇区文件不可当完整应用固件直接运行，恢复应使用保留的 `build-mecanum/C30D_mecanum_ps2_test.bin`。下方手柄、全向轮章节是历史版本说明。

## 串口1数据线下载工具（离线配置）

`Tools/serial_flash.py` 使用本机缓存内固定版本的 stm32loader 1.0.0、pyserial 3.5、progress 1.6.1，包摘要保存在 `~/.cache/c30d-tools/serial-loader-1.0.0/packages.json`。配置来自本项目 C30D 原理图串口1一键下载电路：115200、8E1、DTR 控制复位、RTS 控制 BOOT0，经 Q5/Q6 转换；使用 reset-active-high 与 boot0-active-low。退出用 ROM GO 执行应用，避免依赖此电路无法产生的通用 reset-from-flash 时序。2026-11-30 已通过串口1完成 ISP 身份读取：芯片 ID 0x413、ROM bootloader 0x31、Flash 512 KiB，随后用 GO 返回现有程序。F4 的容量信息须用库内 256 字节批量读取兼容方式，不能直接短读。此次未擦除或写入 Flash，尚未验证串口实际烧录。

默认仅显示下载计划，不打开端口；`--list` 也只枚举 USB 串口，不触发复位。以下从工作区根目录执行：

```bash
python3 CAR/Tools/serial_flash.py
python3 CAR/Tools/serial_flash.py --list
```

在板卡电气故障排除后，使用 `--port 实际串口路径 --probe` 可复位进入 ISP、读取芯片身份和 Flash 容量，再运行原程序，不擦写。使用 `--port 实际串口路径 --flash` 才会备份并烧录：要求芯片 ID 0x413、512 KiB Flash，先两次读取并保存 sector 0（一致才允许擦除），仅擦写起始 16 KiB 扇区，逐字节校验后启动。备份保存在 `CAR/serial-backups/`。不提供解除保护、修改选项字节或整片擦除功能，当前只接受不超过 16 KiB 且向量合法的 BIN 文件。默认文件为当前麦轮测试固件。

此前板卡发生冒烟和地线烧断，已完成电脑端配置、离线测试及一次串口1身份读取，没有进行串口擦写。读取成功不能证明此前电气故障已经排除。

## 历史版本：R3 X 型麦轮手柄方向测试（2026-11-30）

底盘已换成 R3 麦轮无悬挂版，俯视 A 左前、B 右前、C 左后、D 右后，滚子 X 型。当前烧录 `User/mecanum_ps2_test.c` 独立测试程序；下方 PS2 读取测试和旧全向轮控制说明为历史版本。此次未改写旧全向轮的 `Motion_GetTargets` 或 `User/main.c`。

先架空四轮，打开电机使能开关，松开所有按键约 0.1 秒。保持 R2 才接受动作。方向键上/下为前后，左/右为横移，L1/R1 为逆/顺时针旋转；三角、圆、方、叉分别只驱动 A/B/C/D，额外按住 L2 可反转单轮。一次只按一个动作键；松 R2、松动作键、START/SELECT、硬件关闭或无效应答会停车。通信异常、硬件关闭、急停后需先松开全部按键再运行。按用户要求已取消连续运行 3 秒上限：持续按住可持续运行，L2 单轮反转也不设时限；松键、通信异常等停车条件保留。

测试使用开环 PWM，上限 1200/8399，按 30 ms 周期每次增加不超过 120，切换动作或反转先输出零。用户复测后，测试版电气方向设为 A=-1、B=-1、C=+1、D=+1，轮位仍为 A 左前、B 右前、C 左后、D 右后。专用构建宏 `C30D_MECANUM_TEST` 绕过旧底盘正负号，不使用 PID 或旧编码器参数。先逐轮确认：正向应使轮子接地点向车后滚动，再验证整车六种动作。屏幕显示连接、硬件开关状态、动作、A/B/C/D 的有符号 PWM。此版不接受串口运动命令。

```bash
make BUILD_DIR=build-mecanum MAIN_SOURCE=User/mecanum_ps2_test.c BINARY_NAME=C30D_mecanum_ps2_test EXTRA_DEFS=-DC30D_MECANUM_TEST
./Tests/run.sh
```

已编译并通过 ST-Link 写后校验，实机读到有效 PS2 模拟模式应答（73/5A），硬件电机使能为关闭，八路电机 CCR 为零；尚未验证实车电机方向。记录在 `build-mecanum/hardware-verification.json`。本次烧录前的两份一致备份在 `../c30d_bringup/backups/20261130-215923/`，内容是前一版只读取手柄、禁止运动的测试固件。恢复命令（工作区根目录执行）：

```bash
python3 c30d_bringup/tools/stlink_cli.py st-flash --reset write c30d_bringup/backups/20261130-215923/original-flash-read1.bin 0x08000000
```

## PS2 接收器验证（2026-11-30）

已通过 ST-Link 烧录独立的 PS2 测试固件；当前实机运行的是此测试程序，暂不提供串口运动控制。原底盘程序保留在 `User/main.c`。

接线：CLK→PC0、CS→PC1、CMD→PC2、DAT→PC3；塔克带稳压转接板 VCC→5V、GND→GND。断电改线。PC0/1/2 初始化为高电平输出，PC3 为上拉输入，接收器启动等待 1 秒后每 30 ms 轮询。测试程序持续保持八路电机 PWM 为零，不把手柄或串口输入用于电机控制。

屏幕 `LINK OK` 表示收到有效的 PS2 应答；`WAIT PS2` 表示尚未收到有效应答。BTN 显示按下的按键掩码十进制值，LX/LY 和 RX/RY 显示摇杆值；数字模式下摇杆显示零。烧录后已确认程序计时正常、GPIO 配置正确、八路电机 CCR 均为零，但首次验证时尚未收到手柄应答（九字节均为 FF），不能据此宣称断连问题已解决。

编译测试固件：

```bash
make BUILD_DIR=build-ps2 MAIN_SOURCE=User/ps2_diagnostic.c BINARY_NAME=C30D_ps2_test
```

产物：`build-ps2/C30D_ps2_test.bin`；ST-Link 读取记录：`build-ps2/hardware-verification.json`。烧录前原固件已完整读取两次并确认一致，备份在 `../c30d_bringup/backups/20261130-214129/`。从工作区根目录恢复原固件：

```bash
python3 c30d_bringup/tools/stlink_cli.py st-flash --reset write c30d_bringup/backups/20261130-214129/original-flash-read1.bin 0x08000000
```

用于 STM32F407VE / C30D 控制板，支持前进、后退、左右横移和原地双向旋转。A/B/D 使用编码器反馈和独立 PID 调速；C 暂时使用开环控制，见下文。
本仓库负责 STM32 固件；树莓派、视觉和 ROS2 程序不在本次修改范围内。

**当前状态：已使用 ARM GCC 编译并进行 ST-Link 烧录调试。当前修改的实际方向及运行平稳性需手动验证，编码器反馈尚未完成校准。**

C 通道调试配置在 `Hardware/BoardConfig.h`：`C_USE_ENCODER_PID=0` 时保留转速反馈，但不参与驱动计算，避免尚未验证的跳变读数反复切断驱动力。速度参数每单位对应 60 PWM 计数，20 档稳定输出 1200，上限 3200；每 50 ms 最多变化 120，停车立即归零，切换方向仍先停车。此时 C 的速度参数不代表准确 rpm，也不保证四轮等速。编码器验证后才能恢复闭环控制。B/C 的电机方向配置为 `-1`，编码器方向独立校准。

## 底盘与接线位置

按四个电机轴沿半径朝向车中心的全向轮底盘设计。车头取相邻两轮之间的方向，各轮主要滚动方向与车头约成 45°。

俯视小车：

```text
                  ↑ 车头 / FWD

          A 左前             B 右前
                     中心
          C 左后             D 右后
```

将各位置电机及其配套编码器连接到主板同名的 MotorA/B/C/D 接口。A/B/C/D 是本固件约定，接线时按此安排。

## 控制指令

USART1 或 USART3，115200 bps、8N1、无流控。发送 ASCII 文本，每条带换行 `\n`。

| 指令示例 | 动作 |
| --- | --- |
| `FWD,40` | 前进 |
| `BACK,40` | 后退 |
| `LEFT,40` | 向车身左侧横移 |
| `RIGHT,40` | 向车身右侧横移 |
| `CW,40` | 俯视顺时针原地旋转 |
| `CCW,40` | 俯视逆时针原地旋转 |
| `STOP` | 停止驱动 |
| `PING` | 测试通信，回复 `PONG` |

- 数字表示每轮目标转速的绝对值，范围 20～80 rpm；省略时默认 40 rpm。
- `RUN` / `RUN,40` 作为前进指令保留。
- 每 100 ms 重发当前运动指令。达到 500 ms 未收到有效运动或停止指令后，固件在控制周期检查时停止驱动。
- 上电默认停止；PD3 硬件使能关闭时不驱动电机。
- 状态自动上报，含运动方向、各轮目标转速、实际转速及 PWM。
- 本版不支持平移与旋转叠加，不支持逐轮独立指令。

四轮逻辑正方向统一取沿车中心逆时针的切线方向。因此前进时 A/C 为负、B/D 为正；四轮全正对应逆时针旋转。具体轮速表、引脚和校准方法见 [完整接线与协议说明](ROS_CONNECTION.md)。

## 编译和首次使用

1. 用 Keil ARM Compiler 5 打开 `Project.uvprojx`，选择 `C30D_STM32F407_4WD`。
2. 执行 Rebuild，生成 `Objects/C30D_4WD.hex`，再烧录到控制板。
3. 按上述位置接线，架空四轮，校准 `Hardware/BoardConfig.h` 中各轮的 `MOTOR_SIGN_*` 和 `ENCODER_SIGN_*`。方向系数目前均为待校准的 `+1` 初值。
4. 重新编译、烧录，架空低速验证六种动作、`STOP` 和超时停车，再进行落地测试。

`Baseline/C30D_4WD_original.hex` 是 CAR.zip 中保存的旧版固件，**不包含本次全向运动功能**。原压缩包解出的其他编译缓存也不能作为新版固件使用。

## 代码入口

| 路径 | 用途 |
| --- | --- |
| [User/main.c](User/main.c) | 运行状态、四轮 PID 调度、停车逻辑、显示 |
| [Hardware/Motion.c](Hardware/Motion.c) | 六种动作的轮速分配和运动指令解析 |
| [Hardware/ROSBridge.c](Hardware/ROSBridge.c) | 双串口接收、心跳记录、状态反馈 |
| [Hardware/BoardConfig.h](Hardware/BoardConfig.h) | 电机与编码器方向、编码器参数 |
| [ROS_CONNECTION.md](ROS_CONNECTION.md) | 接线、完整协议、轮速表和校准步骤 |
| [Tests/run.sh](Tests/run.sh) | Linux 主机逻辑测试 |

在仓库根目录运行：

```bash
./Tests/run.sh
```

测试覆盖轮速分配、指令解析与分帧、心跳计时、换向状态和反馈长度；不替代 ARM 编译和实车验证。`Tests/support` 中的 CMSIS shim 仅供主机测试，不能加入目标固件的头文件路径。

## Git 版本记录

本目录是独立的本地 Git 仓库。基准标签 `baseline-car-20261127` 保存 CAR.zip 导入时的版本，后续修改通过 Git 提交追踪。

```bash
git status       # 查看当前改动
git diff         # 查看尚未暂存的代码差异
git log --oneline # 查看版本记录
```
