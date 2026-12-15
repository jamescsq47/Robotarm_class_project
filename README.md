# STM32F407ZGT6 小车与六轴机械臂

**请先读 [魔杖编译和使用说明](misson.md)**。F103 新工程在 [wand-bench](wand-bench/)，请使用 `mission_f103`。[三板接线和操作说明](MISSION.md) 包含联调步骤。根目录的 F407 工程是上游历史内容，不用于此次任务。

工程目标为 STM32F407ZGT6（LQFP144），使用板载 8 MHz HSE，SYSCLK 168 MHz。CubeMX 配置在 [car_and_arm.ioc](car_and_arm.ioc)。小车按 `learningL298N` 目录中实际使用的 **两块 MX1919** 模块接线。

机械臂沿用上游 `919e61e` 的角度映射和平滑加减速曲线。每段前 20% 加速，中间 60% 匀速，后 20% 减速。上电后等待串口指令，舵机脉冲由 `arm enable` 开启。`arm pick` 从全零开始，2 秒到 [0,90,80,0,0,0]，3 秒到 [0,155,80,0,0,0] 并停留 0.5 秒，2 秒闭爪到 90° 并停留 0.5 秒，再用 3 秒平滑到 [0,90,80,0,0,90]。最后用 2 秒到 [0,0,0,0,0,80] 并保持。再次抓取前先执行 `arm reset` 并等待复位完成。抓取期间主循环仍能处理串口和停车指令。

## 接线

IOC 的 User Label 写的是线对面模块的端口。有线模块的 GND 与 STM32 GND 相连，UART 使用 **3.3 V TTL**。

| 模块 | STM32 引脚 | IOC User Label | 模块端 |
| --- | --- | --- | --- |
| MPU6050，I²C1 100 kHz | PB6 | `MPU6050_SCL` | SCL |
| | PB7 | `MPU6050_SDA` | SDA |
| BMM150 SEN0529，I²C2 100 kHz | PF1 | `BMM150_SCL` | SCL |
| | PF0 | `BMM150_SDA` | SDA |
| 左侧 MX1919，TIM3 1 kHz | PB0 | `MX1919_LEFT_IN1_IN3` | IN1 + IN3 |
| | PB1 | `MX1919_LEFT_IN2_IN4` | IN2 + IN4 |
| 右侧 MX1919，TIM2 1 kHz | PA15 | `MX1919_RIGHT_IN1_IN3` | IN1 + IN3 |
| | PA1 | `MX1919_RIGHT_IN2_IN4` | IN2 + IN4 |
| RPLIDAR C1，UART4 460800 | PC10 TX | `RPLIDAR_RXD` | C1 RX |
| | PC11 RX | `RPLIDAR_TXD` | C1 TX |
| Zigbee DL-20，UART5 9600 | PC12 TX | `ZIGBEE_RXD` | DL-20 RX |
| | PD2 RX | `ZIGBEE_TXD` | DL-20 TX |
| 电脑 USB-TTL，USART3 115200 | PB10 TX | `USBTTL_RXD` | USB-TTL RXD |
| | PB11 RX | `USBTTL_TXD` | USB-TTL TXD |
| 树莓派 4 Model B，USART2 115200 | PD5 TX | `RASPI_GPIO15_RXD` | GPIO15 RXD，物理 10 脚 |
| | PD6 RX | `RASPI_GPIO14_TXD` | GPIO14 TXD，物理 8 脚 |
| | GND | | GND，物理 6 脚 |
| 机械臂，TIM5 调度 50 Hz | **PC0** | `ARM_P1_SIG` | P1 底座旋转 |
| | PC3 | `ARM_P2_SIG` | P2 肩部 |
| | PA3 | `ARM_P3_SIG` | P3 肘部 |
| | PA5 | `ARM_P4_SIG` | P4 腕部 |
| | PC4 | `ARM_P5_SIG` | P5 夹爪旋转 |
| 夹爪，TIM5 调度 50 Hz | **PC1** | `ARM_P6_SIG` | P6 夹爪开合 |
| ST-LINK，SWD | PA13 | `STLINK_SWDIO` | SWDIO |
| | PA14 | `STLINK_SWCLK` | SWCLK |
| | GND，建议同时接 NRST 及探针要求的目标参考电压 | | GND、NRST、VTref（按探针丝印） |
| 板载 HSE | PH0 / PH1 | `BOARD_HSE_IN` / `BOARD_HSE_OUT` | 板载晶振 |

- **电机**。每块 MX1919 控制同一侧车轮。两组桥共享该侧的方向输入，每个电机单独接一组功率输出。复核模块丝印、供电和电机额定电压。首次运行架空车轮；如某侧方向相反，断电后对调该侧相应电机的两根输出线。
- **舵机**。使用符合舵机规格的外部电源。上电时六路信号为低，收到 `arm enable` 后才开始发送 500 µs 零位脉冲。确认各舵机的机械零位、行程及供电后再带载执行。角度为指令角度，控制器没有位置反馈或碰撞检测。
- **MPU6050**。用 3.3 V 供电，SCL、SDA 上拉至 3.3 V，模块自带上拉时直接使用。AD0 接 GND 对应 0x68，接 3.3 V 对应 0x69。INT/XDA/XCL 可留空。
- **BMM150 SEN0529**。VCC 接 3.3 V，GND 共地，保留默认 I²C 地址 `0x13`（A0=A1=1）。SCL/SDA 上拉至 3.3 V，INT 可留空。固定在底盘上并远离电机、舵机和电源线。
- **雷达**。C1 用独立稳压 5 V，STM32 接 C1 的四线 UART 端。使用 STM32 的 TX 时，断开原 USB 转接板的数据连接。C1 的转动由 `lidar start` / `lidar stop` 控制。其 RX 使用 DMA1 Stream 2 / Channel 4 循环接收。 [思岚 C1 数据手册](https://bucket-download.slamtec.com/9049dfabcba70679557103820a8b6e1dfe938f27/SLAMTEC_rplidar_datasheet_C1_v1.1_cn.pdf)
- **串口**。四个 UART 均为 8N1、无流控。USB-TTL 只接 TXD、RXD、GND，板子独立供电。若板载 CH340 的 TX 已接 PB11，可直接用板载串口。外置 USB-TTL 接入前先断开板载 TX 路径，避免两个 TX 同时驱动 PB11。树莓派独立供电，只接数据线与地线。若开发板另有 LCD/FSMC 扩展，确认它没有同时占用 PD5、PD6。

## 电脑串口指令

串口助手选择 USART3 对应的 COM，设置 115200、8N1，使用 ASCII 文本，勾选发送回车或换行。上电提示为 `READY CAR_ARM F407 protocol=1`。已启动时可发 `ping`，收到 `OK PONG` 即可确认链路。树莓派 USART2 使用同一协议，回复只发回提问的串口。

| 命令 | 功能 |
| --- | --- |
| `help` / `status` | 查看指令、车轮目标与当前 PWM、剩余运动时间、机械臂和雷达状态 |
| `car 25 25 1000` | 左右各正向 25%，运行 1000 ms；签名格式为 `car 左 右 [毫秒]`，`m` 是别名 |
| `car 100 100 2000` | 四轮正转，目标占空比 100%，2 秒内包含软启动和全占空比运行 |
| `car -25 -25 1000` / `car -25 25 1000` | 后退 / 差速转向 |
| `car stop` | 小车四路电机输入立即为低，车轮滑行 |
| `arm enable` / `arm disable` | 开启舵机输出并命令全零 / 停止舵机脉冲，负载可能失去保持力 |
| `arm move 30 60 90 45 20 10 2000` | 2 秒平滑移动到六个关节目标角度 |
| `arm reset` / `arm pick` | 单独用 5 秒回零 / 从全零执行抓取，全程约 13.20 秒，结束时夹爪保持 80° |
| `arm status` / `arm stop` | 查询指令角度 / 中止动作并保持最后下发的角度 |
| `stop` / `!` | 停小车并中止机械臂动作，机械臂保持最后指令角度。发送 `!` 无需回车，之后先补发换行再发新命令 |
| `imu` | MPU6050 六轴数据，单位 mg、mdps，以及样本年龄和 I²C 地址 |
| `mag` | BMM150 三轴磁场、水平磁航向、样本年龄和 I²C 地址 |
| `pi on` / `pi off` | 在电脑 USB-TTL 打开或关闭树莓派发往 STM32 的文本显示 |
| `pi last` | 查看最近一行树莓派文本、监听状态和监听队列丢弃数 |
| `lidar start` / `lidar stop` / `lidar status` | 开始或停止扫描，查看健康码、帧和距离摘要 |
| `lidar frame` | 导出最近一整圈 360 格，供电脑或树莓派读取 |
| `zigbee status` / `zigbee send hello` | 查询 DL-20 最近一行和收包统计 / 发送一行透传文本 |

小车左右占空比用 -100～100 的整数表示，正值正转，负值反转，0 停止。输入时省略百分号。运动时长范围为 100～10000 ms，省略时为 1000 ms。到期直接滑行停机，持续移动时可在到期前发送新命令续期。PWM 每 10 ms 最多增加一个百分点，从静止升到 100% 约需 1 秒，换向前至少全低 500 ms。两路控制口发往同一机构的目标以最后接受的一条为准。机械臂在运动中会拒绝新的移动目标，发送 `arm stop` 后可以重新下达。角度范围 0～180°，动作时间为 20～600000 ms，且为 20 ms 的整数倍。

普通命令以 CR、LF 或 CRLF 结束，最长 191 个字符。控制口把 `!` 保留为停车字符。收到时会清除两路控制口当时排队的指令，并中止当前运动。UART 错误或坏行会丢弃损坏输入并停止运动。DL-20 的接收文本保存在状态中供查询，支持原 MagicWand 的文本遥测格式。无线端输入仅作为数据处理。设备未接或数据过期时，查询会返回 `ERR` 或显式的过期状态。雷达和 IMU 数据可供树莓派使用，小车移动由串口命令控制。

下方旧版整车示例只适用于历史固件。三板任务请使用 [misson-car 的磁力计说明](MISSION.md#小车磁力计安装与航向)，小车 +Y 朝前、+X 朝右。

旧版 `mag` 回包形如 `DATA MAG addr=0x13 age_ms=12 field_nt=42000,-26000,34000 heading_cdeg=32824`。`field_nt` 是经芯片出厂参数补偿的 X、Y、Z 磁场，单位为 nT，1000 nT 为 1 µT。模块水平安装、X 轴朝车头且 Y 轴朝左时，`heading_cdeg` 为从磁北顺时针计的航向，除以 100 得到度数。水平磁场分量为零时返回 `-1`。需要在装车后校准车体磁干扰，并根据需要加入倾斜补偿和当地磁偏角。模块缺失、读数无效或数据过期时返回 `ERR MAG_UNAVAILABLE`。

## 树莓派串口

在 Raspberry Pi OS 执行 `sudo raspi-config`，进入 **Interface Options → Serial Port**。关闭登录控制台，启用硬件串口，重启后检查 `ls -l /dev/serial0`。设备节点通常由 `dialout` 组授权。 [Raspberry Pi 官方 UART 配置](https://www.raspberrypi.com/documentation/computers/configuration.html#configuring-uarts)

监听默认关闭。用电脑 USB-TTL 的串口助手以 ASCII 文本和 CRLF 发送 `pi on`，看到 `OK PI_MONITOR ON` 后，树莓派每发一条有效格式的文本行，电脑就会看到 `DATA PI_RX text=...`。例如树莓派发送 `ping`，电脑显示 `DATA PI_RX text=ping`，STM32 仍向树莓派回复 `OK PONG`。UTF-8 非 ASCII 字节和未完成的命令行由原串口协议处理。树莓派发送停车字符 `!` 时也会显示。

`pi off` 关闭实时显示并清空待显示队列。`pi last` 随时可查最近一行，尚未收到时 `text=` 为空。电脑串口忙且监听队列满时，只丢弃监听副本，可从 `pi last` 的 `dropped=` 查看自开机以来的丢弃数。树莓派原来的指令处理和回包照常运行。

例如装好 `python3-serial` 后，可在树莓派终端运行下面的连通性检查。

```bash
python3 - <<'PY'
import serial

with serial.Serial("/dev/serial0", 115200, timeout=1) as port:
    port.reset_input_buffer()
    for command in (b"ping", b"status", b"imu"):
        port.write(command + b"\n")
        print(port.readline().decode("ascii", errors="replace").strip())
PY
```

使用 `lidar frame` 时按 `FRAME_BEGIN id bins age_ms`、多行 `FRAME_DATA id 起始角度 距离…`、`FRAME_END id` 收齐同一 ID 的 360 格。每格代表 1°，从 0° 开始，距离单位 mm，0 表示未知。角度以雷达自身坐标为准；车头方向要根据实际安装标定。自动程序可用短时 `car` 命令及续期控制车轮，同时按需读取传感器。

## 编译和烧录

将带 Cortex-M4 Thumb 硬浮点运行库的 Arm GNU 工具链、CMake 3.22 或更新版本和 Ninja 加入 PATH。可以使用 STM32CubeCLT 自带的工具链。首次配置时可用 `-DARM_GNU_PREFIX=<路径及前缀>` 指定另一套 GNU 工具。在本工程根目录运行。

```powershell
cmake --preset Release
cmake --build --preset Release
```

固件输出为 `build/Release/car_and_arm.elf`、`car_and_arm.hex`、`car_and_arm.bin`。在 STM32CubeProgrammer 选 ST-LINK / SWD，连接后下载并校验 HEX。也可以在 ST-LINK、目标板及其独立供电都接妥后执行。

```powershell
STM32_Programmer_CLI -c port=SWD -w build/Release/car_and_arm.hex -v -rst
```

BOOT0 接低电平，从 Flash 启动。首次上电可断开舵机和电机电源，先通过 `ping`、`status` 验证电脑和树莓派链路，再读 `imu`、跑雷达、查 Zigbee。随后架空车轮测试短时低占空比及停车，最后单独校准舵机。独立看门狗约 1 秒，更新由主循环完成。应用故障处理会先把运动输出拉低。

CubeMX 使用 CMake 和 STM32Cube FW_F4 V1.28.3 生成初始化代码及 `cmake/stm32cubemx/CMakeLists.txt`。应用主体在 `App/`，上游动作轨迹与姿态数据在 `Core/Src/servo_motion.c`。再次生成时保留 USER CODE，确认 `main.c` 的 `RobotApp_Init/Process` 和 `TIM5_IRQHandler` 的 `ArmPwm_IRQHandler` 都在。变更引脚后，同时检查 `RobotApp_FaultOutputs` 的 GPIO 分组。构建在生成 HEX 和 BIN 前检查 ELF 的 Thumb 指令映射。

## 离线测试

在原生 C 编译器环境中运行下列命令。Windows 可使用 Visual Studio 的 x64 开发者命令行。测试使用模拟寄存器和 HAL，接线、电源、机械零位及实体链路仍需上板确认。

```powershell
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```
