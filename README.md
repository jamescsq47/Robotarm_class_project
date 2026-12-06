# STM32F407ZGT6 小车与六轴机械臂

工程目标为 STM32F407ZGT6（LQFP144），使用板载 8 MHz HSE，SYSCLK 168 MHz。CubeMX 配置在 [car_and_arm.ioc](car_and_arm.ioc)。小车按 `learningL298N` 目录中实际使用的 **两块 MX1919** 模块接线。

机械臂沿用上游 `919e61e` 的角度映射和平滑加减速曲线。每段前 20% 加速，中间 60% 匀速，后 20% 减速。上电后等待串口指令，舵机脉冲由 `arm enable` 开启。`arm pick` 从全零开始，2 秒到 [0,90,80,0,0,0]，3 秒到 [0,155,80,0,0,0] 并停留 0.5 秒，2 秒闭爪到 90° 并停留 0.5 秒，再用 3 秒平滑到 [0,90,80,0,0,90]。最后用 2 秒到 [0,0,0,0,0,80] 并保持。再次抓取前先执行 `arm reset` 并等待复位完成。抓取期间主循环仍能处理串口和停车指令。

## 接线

IOC 的 User Label 写的是线对面模块的端口。有线模块的 GND 与 STM32 GND 相连，UART 使用 **3.3 V TTL**。

| 模块 | STM32 引脚 | IOC User Label | 模块端 |
| --- | --- | --- | --- |
| MPU6050，I²C1 100 kHz | PB6 | `MPU6050_SCL` | SCL |
| | PB7 | `MPU6050_SDA` | SDA |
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
- **雷达**。C1 用独立稳压 5 V，STM32 接 C1 的四线 UART 端。使用 STM32 的 TX 时，断开原 USB 转接板的数据连接。C1 的转动由 `lidar start` / `lidar stop` 控制。其 RX 使用 DMA1 Stream 2 / Channel 4 循环接收。 [思岚 C1 数据手册](https://bucket-download.slamtec.com/9049dfabcba70679557103820a8b6e1dfe938f27/SLAMTEC_rplidar_datasheet_C1_v1.1_cn.pdf)
- **串口**。四个 UART 均为 8N1、无流控。USB-TTL 只接 TXD、RXD、GND，板子独立供电。若板载 CH340 的 TX 已接 PB11，可直接用板载串口。外置 USB-TTL 接入前先断开板载 TX 路径，避免两个 TX 同时驱动 PB11。树莓派独立供电，只接数据线与地线。若开发板另有 LCD/FSMC 扩展，确认它没有同时占用 PD5、PD6。

## 电脑串口指令

串口助手选择 USART3 对应的 COM，设置 115200、8N1，使用 ASCII 文本，勾选发送回车或换行。上电提示为 `READY CAR_ARM F407 protocol=1`。已启动时可发 `ping`，收到 `OK PONG` 即可确认链路。树莓派 USART2 使用同一协议，回复只发回提问的串口。

| 命令 | 功能 |
| --- | --- |
| `help` / `status` | 查看指令、车轮目标与当前 PWM、剩余运动时间、机械臂和雷达状态 |
| `car 25 25 1000` | 左右各正向 25%，运行 1000 ms；签名格式为 `car 左 右 [毫秒]`，`m` 是别名 |
| `car -25 -25 1000` / `car -25 25 1000` | 后退 / 差速转向 |
| `car stop` | 小车四路电机输入立即为低，车轮滑行 |
| `avoid goto X_MM Y_MM` | 向固定平面坐标行驶并绕障，单位毫米 |
| `avoid start [角度]` | 静止时启动航向保持与雷达绕障。省略角度时沿当前车头方向前进 |
| `avoid status` / `avoid stop` | 查询避障状态、航向和估算距离 / 结束避障并停车 |
| `arm enable` / `arm disable` | 开启舵机输出并命令全零 / 停止舵机脉冲，负载可能失去保持力 |
| `arm move 30 60 90 45 20 10 2000` | 2 秒平滑移动到六个关节目标角度 |
| `arm reset` / `arm pick` | 单独用 5 秒回零 / 从全零执行抓取，全程约 13.20 秒，结束时夹爪保持 80° |
| `arm status` / `arm stop` | 查询指令角度 / 中止动作并保持最后下发的角度 |
| `stop` / `!` | 停小车并中止机械臂动作，机械臂保持最后指令角度。发送 `!` 无需回车，之后先补发换行再发新命令 |
| `imu` | MPU6050 六轴数据，单位 mg、mdps，以及样本年龄和 I²C 地址 |
| `lidar start` / `lidar stop` / `lidar status` | 开始或停止扫描，查看健康码、帧和距离摘要 |
| `lidar frame` | 导出最近一整圈 360 格，供电脑或树莓派读取 |
| `zigbee status` / `zigbee send hello` | 查询 DL-20 最近一行和收包统计 / 发送一行透传文本 |

小车左右占空比范围为 -80～80，带方向。运动时长范围为 100～10000 ms，省略时为 1000 ms。到期直接滑行停机，持续移动时可在到期前发送新命令续期。PWM 每 10 ms 最多增加一个百分点，换向前至少全低 500 ms。两路控制口发往同一机构的目标以最后接受的一条为准。机械臂在运动中会拒绝新的移动目标，发送 `arm stop` 后可以重新下达。角度范围 0～180°，动作时间为 20～600000 ms，且为 20 ms 的整数倍。

普通命令以 CR、LF 或 CRLF 结束，最长 191 个字符。控制口把 `!` 保留为停车字符。收到时会清除两路控制口当时排队的指令，并中止当前运动。UART 错误或坏行会丢弃损坏输入并停止运动。DL-20 的接收文本保存在状态中供查询，支持原 MagicWand 的文本遥测格式。无线端输入仅作为数据处理。设备未接或数据过期时，查询会返回 `ERR` 或显式的过期状态。雷达和 IMU 数据可供树莓派使用，小车移动由串口命令控制。

## 定点导航、航向保持与雷达避障

车身静止时，通过电脑 USART3 或树莓派 USART2 发送一次 `avoid goto 2000 0`，目标是启动时车头正前方 2 米的位置。每次启动导航以当前车身中心为原点，初始车头方向为 +X，左侧为 +Y。命令接受 X 为 0～10000 mm、Y 为 −10000～10000 mm。固件每次更新估算位置后，重新计算车到固定目标的方位角。绕障后会转向目标。接近目标时，直行检测距离随剩余路程缩短，至少检查 150 mm。

`avoid status` 在定点模式下报告估算的 `x_mm`、`y_mm`，固定的 `goal_mm` 和估算剩余距离 `remaining_mm`。估算位置进入目标半径 120 mm 时停车并报告 `arrived`。每比上一次记录的位置至少接近目标 25 mm，就更新时间和距离基准。连续 5 秒没有达到新的基准时报告 `no_progress`。雷达阻挡直行、需要绕行时，允许这段时间最多延长至 10 秒。沿原路来回或者换绕行方向都不会重置计时。近处越过目标或绕行超过预算时报告 `goal_missed`。120 mm 是软件采用的判断半径，实车行程误差和滑行距离需另行测量。

两种模式均会自动请求启动雷达，采集 20 个 MPU6050 样本（约 1 秒）校准零偏，再等待有效扫描。单独测试航向时可用 `avoid start -20`，以启动时的车头为 0°，左正右负，范围 −90° 到 +90°。航向模式持续行驶，直到收到停车命令或遇到障碍、传感器故障。

- 车身按宽 200 mm、长 250 mm 的矩形计算。雷达安装于横向中心，距前沿 50 mm，0° 朝向车头。程序使用前方 ±90°，将 C1 顺时针递增的扫描角转换为车身坐标。车身外留 100 mm，另加 20 mm 离散检查余量。[C1 扫描坐标定义](https://bucket-download.slamtec.com/2d4664be9f9f5c748f3b608f2cf1862962b168eb/SLAMTEC_rplidar_datasheet_C1_v1.1_en.pdf#page=11)
- 每圈比较直行、左弧和右弧的扫掠范围。直行提前检查车中心前进 900 mm 的范围，圆弧检查 450 mm，标称半径 650 mm。直行使用左右各 25% 的占空比，转弯使用外侧 25%、内侧 19%。实车转弯半径、最低可用占空比和滑行距离需实测，10 cm 是规划留距。
- 车头前的障碍点会拦截候选路线。少量缺失角度用两侧有效近邻保守估计，较大的无回波区域保留为未知。没有可通过的候选时状态变为 `blocked`。雷达帧或 MPU 数据超时也会停车，下一次行驶需重新下达命令。
- MPU 的 +Z 朝上，+X 朝前，+Y 朝左。Z 轴陀螺积分得到相对航向。前向加速度扣除静止偏置后积分估算速度，再按当前航向把每段位移分解到 X、Y。路面倾斜、振动和零偏会使估算坐标漂移。避障净距使用实时雷达。
- `avoid stop`、`car stop`、`stop`、`!` 和 `lidar stop` 均能结束避障。手动 `car` 指令可接管车轮。

## 树莓派串口

在 Raspberry Pi OS 执行 `sudo raspi-config`，进入 **Interface Options → Serial Port**。关闭登录控制台，启用硬件串口，重启后检查 `ls -l /dev/serial0`。设备节点通常由 `dialout` 组授权。 [Raspberry Pi 官方 UART 配置](https://www.raspberrypi.com/documentation/computers/configuration.html#configuring-uarts)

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
