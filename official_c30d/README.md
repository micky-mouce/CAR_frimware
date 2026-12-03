# R3 无悬挂麦轮：官方 C30D 固件适配

来源为用户提供的 `5.STM32F407VET6_L150Pro_C30D(2.0)_小车_标准库版_STM32源码_霍尔编码器_2025.11.14.zip`，原包 SHA-256 为 `58c132b68c90c0d37c514e8a209556758ebeeeb9a634181bebec4a675687b361`。保留官方 FreeRTOS 9、100 Hz 运动控制、摇杆映射、速度平滑和四路增量 PI。源文件转换为 UTF-8；保留厂家版权头。本目录是按实际接线修改的官方源码，不能当作未经修改的原包。

## 本车参数

- 车型固定为 X 型麦轮，接口 A=左前、B=右前、C=左后、D=右后。
- GMR 500 PPR × 四倍频 × 30:1 = **60000 计数/车轮一圈**。
- 沿用官方 75 mm 轮径、半轮距 0.093 m、半轴距 0.085 m；整车旋转精度仍需实测。
- 默认 `RC_Velocity=1000`，单位 mm/s。左摇杆纯前进推满约为 1 m/s；并非所有车轮在组合运动中都固定为 1 m/s。实际轮速由编码器反馈，受电机能力限制。
- PI 保留厂家 `Kp=700、Ki=700`，尚未进行落地负载调参。
- 摇杆死区沿用官方中心 128、偏差小于 20 的规则。
- 输出保持当前已经验证的 A/B 电气反向、C/D 正向。桥驱动和 PWM 引脚均按旧 PS2 程序核对：A=TIM10_CH1/TIM11_CH1，B=TIM9_CH1/CH2，C=TIM1_CH1/CH2，D=TIM1_CH3/CH4。对应编码器反馈符号为 A+、B-、C+、D-；原始计数符号不是车轮前进方向。

## 手柄与停车

PS2 接收器 CLK→PC0、CS→PC1、CMD→PC2、DAT→PC3，沿用已验证的上拉和 16 μs 时序。USB 手柄不参与此构建，不依赖 IMU 型号检测来选择手柄接口。此硬件配置固定 PS2 模式，避免巡线模式重配 PC0～PC3。

上电等待至少 10 秒，手柄切为模拟模式、三个使用的摇杆轴回中，打开 Motor，再按一次 **START** 解锁。左摇杆控制前后和横移，右摇杆左右控制旋转；不需要按住 R2。SELECT、Motor OFF 或无效手柄应答会清除解锁；恢复后需回中再按 START。摇杆回中停止，停止时清除 PI 积累，避免下次启动继承旧输出。官方 L1/L2 加减速逻辑仍保留。

断连/硬件禁用不驱动电机，零命令输出八路 CCR=0。断言及 HardFault 停止输出。未宣称完成实际负载 PI、刹停距离或轨迹精度测试。

## 构建与恢复

`make -C CAR/official_c30d`（从工作区根目录执行）。使用本机 ARM GCC 13.2.1 和 newlib；为官方 FreeRTOS 9 内核使用对应 `FreeRTOS/FreeRTOS` 仓库 `V9.0.0` 的 GCC/ARM_CM4F port.c、portmacro.h；补齐 GCC 启动、完整中断表、链接脚本和串口重定向，不使用半主机调用。

产物 `build/C30D_R3_official.bin`。`USER/WHEELTEC.uvprojx` 是厂家原始工程清单；本次适配使用本目录 Makefile，不能依赖未更新的原始 Keil 清单重新构建。

安装工具 `../Tools/flash_official.py` 默认只显示计划。显式 `--flash --port ...` 才进入 ISP：确认芯片 0x413/512 KiB，两次读取并保存全部 Flash、比较一致后，仅擦除镜像覆盖的扇区，写后逐字节校验并校验其他扇区未变，再 GO。它支持官方镜像超过 16 KiB 的情况；旧版 `serial_flash.py` 16 KiB 限制不变。

完整备份位于 `../serial-backups/official-时间戳/`；两个 `flash-read*.bin` 是可用于完整恢复的镜像。迁移前源码和键盘固件已提交至 Git **3685a0b**。

## 验证与诊断

`python3 CAR/official_c30d/GCC/test_motion.py` 测试实际源码中的六向运动、组合运动、60000 计数换算、PI 输出方向和停车清除；`python3 CAR/Tests/test_flash_official.py` 验证多扇区写入、保留其他扇区、备份不一致拒绝擦除。

USART1 115200、8N1，每 100 ms 输出 `R3OFF` 记录：`EN` 为硬件使能，`LINK` 为 PS2 已解锁标志（不等于物理连接标志），`CPR=60000`，`SET=1000`，`TA..TD/VA..VD` 为目标/实测轮速 mm/s，`PA..PD` 为逻辑 PWM。该串口不兼容旧键盘窗口；旧键盘服务已停止。

本次安装已完成：完整备份两份一致，镜像回读及未覆盖扇区校验通过；20 帧静止反馈均为 `EN=0、CPR=60000、SET=1000`，四轮目标和逻辑 PWM 全零。见 `installation.json`、`runtime-verification.json`。未执行电机运动测试。

2026-12-03 方向修正：首次迁移漏改了厂家 `motor.h` 中 C/D 的反向 CCR 定义，已改回旧 PS2 版的实际引脚顺序并同步 C/D 反馈符号。`GCC/test_driver_mapping.py` 直接比较旧 PS2 驱动与新固件，停车及前后/左右/双向旋转全部八路 PWM 寄存器方向一致。摇杆轴、60000 计数、默认 1 m/s 与 PI 参数保持原设置。
