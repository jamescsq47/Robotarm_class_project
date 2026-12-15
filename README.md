# STM32F407ZGT6 小车与六轴机械臂

**请先读 [小车编译和使用说明](misson.md)**。此目录为 F407 整车工程。魔杖按两次键即可启动联合流程。[三板完整接线与协议](MISSION.md) 包含联调步骤。下文为原有独立调试说明。

单独运行 [红盒视觉抓取](https://github.com/jamescsq47/Robotarm_class_project/blob/raspberry-pi-vision/DEMO.md) 时，可用 `vision watch` 静态检查、`vision dock` 只对准停车、`vision start` 对准后抓取。上电不会自行行驶。

视觉转向采用外侧 60%、内侧 0%，计划点动 100～250 ms。若陀螺仪或新图像显示已接近目标方向，允许提前停止以免转过头。转向时按图像偏差判断进展，4 秒未改善会报 `turn_no_progress`。直行和向前点动按雷达距离判断，8 秒未缩短至少 20 mm 会报 `no_progress`。检查图像延迟时使用 `age_ms` 和 `rx_ms`，树莓派和 STM32 均需更新。

在 `vision dock` 和 `vision start` 下，雷达正常出帧且正前方有足够采样时，即使全部距离为零，红盒完整锁定后也可起步。起步时前方 ±60° 都没有回波且无历史目标距离，先以 35% 双轮直行约 200 ms，再按图像偏差纠正方向。若测距提前恢复，立即采用实测距离。目标方向回波缺失期间，直行显示 `reason=echo_forward`，`range_mm=0` 表示距离未知。连续缺失最长 1.5 秒，最后目标距离或当前前方最近回波在停车点外 500 mm 以内时缩至 250 ms，超时停车显示 `echo_timeout`。进入停车点外 220 mm 内或正在确认抓取时，无回波就停下等待（`wait_echo`）。无回波时不触发抓取。视觉也丢失、扫描缺口过大或雷达断流时停车。请在空旷场地测试，零回波不能证明前方空旷。

本地固件允许行驶中短暂漏识别。树莓派仍发送有效的 `lock=0` 报文时，最多容忍连续 5 帧，且距最后一次有效图像的采集时间不得超过 250 ms。仅在已直行、雷达持续测得目标且前方最近回波也超过目标停车距离加 220 mm 时，保持 35% 双轮输出（`vision_hold`）。转向、点动和接近目标时暂停等候（`relock`），恢复后依据新图像和扫描重新判断。漏识别清空抓取稳定计数。超时、雷达失效、无目标回波或报文错误仍停车。状态中的 `misses` 为当前连续漏识别数量，`missed_total` 为本次任务起步后的累计漏识别数量。

工程目标为 STM32F407ZGT6（LQFP144），使用板载 8 MHz HSE，SYSCLK 168 MHz。CubeMX 配置在 [car_and_arm.ioc](car_and_arm.ioc)。小车按 `learningL298N` 目录中实际使用的 **两块 MX1919** 模块接线。

机械臂沿用上游 `919e61e` 的角度映射和平滑加减速曲线。每段前 20% 加速，中间 60% 匀速，后 20% 减速。上电后等待串口指令，舵机脉冲由 `arm enable` 开启。`arm pick` 从全零开始，2 秒到 [0,90,80,0,0,0]，3 秒到 [0,155,80,0,0,0] 并停留 0.5 秒，2 秒闭爪到 90° 并停留 0.5 秒，再用 3 秒平滑到 [0,90,80,0,0,90]。最后用 2 秒到 [0,0,0,0,0,80] 并保持。再次抓取前先执行 `arm reset` 并等待复位完成。抓取期间主循环仍能处理串口和停车指令。

本目录以本地 `arm_and_car` 为基础，接入了 GitHub `avoid` 分支 `f0a5948` 的导航模块和算法测试。 [避障模块来源](https://github.com/jamescsq47/Robotarm_class_project/commit/f0a59484acdd7819ce3e75f5403049768e5f6bba)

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
| `avoid goto 2000 0` | 启动定点避障 demo，目标为启动时车头正前方 2 米 |
| `avoid start [角度]` | 启动连续避障，省略角度时沿车头起步，可在只使用雷达的模式下继续绕障 |
| `avoid status` / `avoid stop` | 查看避障状态和估算位置 / 结束避障并停止驱动 |
| `arm enable` / `arm disable` | 开启舵机输出并命令全零 / 停止舵机脉冲，负载可能失去保持力 |
| `arm move 30 60 90 45 20 10 2000` | 2 秒平滑移动到六个关节目标角度 |
| `arm reset` / `arm pick` | 单独用 5 秒回零 / 从全零执行抓取，全程约 13.20 秒，结束时夹爪保持 80° |
| `arm status` / `arm stop` | 查询指令角度 / 中止动作并保持最后下发的角度 |
| `stop` / `!` | 停小车并中止机械臂动作，机械臂保持最后指令角度。发送 `!` 无需回车，之后先补发换行再发新命令 |
| `imu` | MPU6050 六轴数据，单位 mg、mdps，以及样本年龄和 I²C 地址 |
| `imu cal still` / `imu cal forward` | 先静止校准重力和陀螺零偏，再手推车标定车头方向 |
| `imu pose` | 查询校准状态、相对转角与车体坐标系的加速度 |
| `mag` | BMM150 三轴磁场、水平磁航向、样本年龄和 I²C 地址 |
| `pi on` / `pi off` | 在电脑 USB-TTL 打开或关闭树莓派发往 STM32 的文本显示 |
| `pi last` | 查看最近一行树莓派文本、监听状态和监听队列丢弃数 |
| `lidar start` / `lidar stop` / `lidar status` | 开始或停止扫描，查看健康码、帧和距离摘要 |
| `lidar frame` | 导出最近一整圈 360 格，供电脑或树莓派读取 |
| `zigbee status` / `zigbee send hello` | 查询 DL-20 最近一行和收包统计 / 发送一行透传文本 |

小车左右占空比用 -100～100 的整数表示，正值正转，负值反转，0 停止。输入时省略百分号。运动时长范围为 100～10000 ms，省略时为 1000 ms。到期直接滑行停机，持续移动时可在到期前发送新命令续期。手动驱动 PWM 每 10 ms 最多增加一个百分点，从静止升到 100% 约需 1 秒，换向前至少全低 500 ms。两路控制口发往同一机构的目标以最后接受的一条为准。机械臂在运动中会拒绝新的移动目标，发送 `arm stop` 后可以重新下达。角度范围 0～180°，动作时间为 20～600000 ms，且为 20 ms 的整数倍。

普通命令以 CR、LF 或 CRLF 结束，最长 191 个字符。控制口把 `!` 保留为停车字符。收到时会清除两路控制口当时排队的指令，并中止当前运动。UART 错误或坏行会丢弃损坏输入并停止运动。DL-20 的接收文本保存在状态中供查询，支持原 MagicWand 的文本遥测格式。无线端输入仅作为数据处理。设备未接或数据过期时，查询会返回 `ERR` 或显式的过期状态。雷达和 IMU 数据可供树莓派使用，小车移动由串口命令控制。

`mag` 回包形如 `DATA MAG addr=0x13 age_ms=12 field_nt=42000,-26000,34000 heading_cdeg=23824`。`field_nt` 是经芯片出厂参数补偿的 X、Y、Z 磁场，单位为 nT，1000 nT 为 1 µT。模块水平安装、+Y 朝车头且 +X 朝右时，`heading_cdeg` 为从磁北顺时针计的航向，除以 100 得到度数。水平磁场分量为零时返回 `-1`。模块缺失、读数无效或数据过期时返回 `ERR MAG_UNAVAILABLE`。

魔杖联动任务按 `atan2(−X, Y)` 计算车头磁航向，无需转圈标定。发送 `mission heading` 可查看 `model=y_forward x_offset_cdeg=9000 trim_cdeg=0`。+X 相对车头顺时针 90° 的安装关系已计入，默认修正量保持 0。装车时请避开磁干扰，倾斜和附近铁件可能引起角度偏差。操作流程见 [MISSION.md](MISSION.md)。

## MPU6050 安装校准

1. 将车停在水平地面，发送 `imu cal still`。约 1 秒内保持静止，再发 `imu pose`，等到 `cal=ready`、`up=1` 和 `yaw_valid=1`。软件会用静止读数确定车体向上方向和陀螺零偏，并把当前车头朝向记为 0°。`up_z_milli` 接近 `-1000` 表示模块的 +Z 指向下方。
2. 从静止发送 `imu cal forward`，随后在 8 秒内沿车头方向直线推一下小车。启动加速度需持续约 150 ms，保持直线，避免初始抖动和急刹。看到 `cal=ready axes=aligned` 说明前向已标定。推车采样被打断时，程序会等车停稳并重新收集，仍使用本次命令的 8 秒窗口。出现 `cal=failed` 时让车停稳，再重试该步。
3. 用 `imu pose` 查结果。`yaw_cdeg` 除以 100 得到相对转角，正为左转，负为右转。`yaw_rate_mdps` 除以 1000 得到每秒转过的角度。`axes=aligned` 时 `forward_mg`、`left_mg` 分别是向前和向左的加速度。匀速移动时这两个值可能接近零。加速度的正负只能表示加速方向。

校准过程由人工保持静止或推车，固件不驱动车轮。掉电或复位后需要重新校准。`yaw_valid=0` 表示尚未建立角度参考，或样本中断导致连续角度丢失。重新静止校准可将当前车头设为 0°。实时转角从陀螺积分得出，长时间运行会漂移。校准数据用于避障算法的车体坐标转换。

`imu pose` 的 `detail` 字段显示最近的校准诊断。`wait_push` 表示还在等待有效推车，`push_unstable` 表示推车动作的幅度或方向不连续。`still_accel` 和 `still_gyro` 表示静止样本超出对应阈值，`imu_gap` 表示采样发生中断。

## 避障 demo

车身停稳后，发送 `avoid start` 运行连续避障。启动时采集 20 个静止样本，重新估算陀螺零偏和竖直方向。安装倾角变化不足约 5° 时，会把已标定的前向重新投影到水平面。若绕竖直方向重新安装过模块，请先发 `imu cal still` 清除原来的前向。前向未知且直行净空足够时进入 `aligning`，左右轮目标均为 40%。连续避障的尝试上限为 1.2 秒。无角度参数的 `avoid start` 在无法标定时可使用 `mode=radar` 做局部避障，指定非零角度时仍要求标定成功。

自动标定时 MPU6050 读取间隔由 50 ms 缩至约 10 ms。以静止三轴加速度均值的单位向量 u 表示向上方向，水平加速度为 a − (a·u)u，偏航角速度为 (ω − 零偏)·u。模块可以倾斜或倒装，但应固定在车身上，校准和行驶时地面应基本水平。算法在最近 350 ms 内累积水平加速度乘采样间隔，滤掉小于 0.006 g 的样本，限制大冲击的权重，跳过明显转动和竖直冲击。至少需要 3 个有效样本，单点权重不得超过一半。

`imu pose` 和带雷达帧的 `DATA AVOID_DECISION` 会报告所选起步窗口的速度增量 `dv_mm_s` 和方向一致性 `coh_pct`。一致性为合向量长度除以各向量长度之和。达到 38 mm/s 且一致性达到 72% 时采用合向量作为前向，进入 `mode=imu`。这两个数值只诊断起步信号，不能当作当前车速或定位精度。`detail=weak_push` 表示信号不足，`turning` 表示转动过快，`push_unstable` 表示方向不一致或有明显颠簸。

`avoid goto 2000 0` 使用相同的自动启动流程，目标是启动时车头正前方 2 米。启动时以车身中心为原点，车头为 +X，左侧为 +Y，X 接受 0～10000 mm，Y 接受 −10000～10000 mm。直行标定最长 1.8 秒，识别成功就立即选路。已有前向且首条路径为直行时，先输出 40%/40%，下一帧按正常策略行驶。正常直行目标为 35%/35%。

如果没有完成前向标定，但起步速度增量达到 15 mm/s、一致性达到 50%、航向有效且估算速度大于零，定点模式可在标定超时、接近目标或需要转向时进入 `mode=imu_weak`。这个模式只在本次任务中使用起步加速度估出的临时前向，误差可能较大，`imu pose` 仍显示 `axes=unset`。起步证据不足会停车并报告 `align_failed`。标定期间仍检查直行净空、目标距离及传感器数据是否过期。

`avoid status` 的 `odom=imu` 表示使用 MPU6050 估算里程，`odom=none` 时不累加里程。`speed_mm_s` 为估算前向速度，`distance_est_mm` 为累计路程，`remaining_mm` 为估算位置与目标之间的直线距离。直行和转弯都不使用 PWM 估速。纯雷达模式只做局部避障。

自动标定和 IMU 行驶阶段约每 10 ms 读取一次 MPU6050。程序从三轴加速度中减去静止均值，投影到车头方向，忽略小于 0.004 g 的前向分量。积分得到前进速度，再用相邻速度的平均值和采样间隔计算路程，按陀螺仪积分得到的区间中点航向更新 X、Y。标定期间保留原始样本，前向确定后从起步位置重新计算。停车时速度归零，匀速滑行时保留速度。算法假定车身不倒退、无明显侧滑、传感器安装固定且路面基本水平。

`arrived` 表示估算位置进入目标半径 120 mm。定点模式在航向误差超过 10° 时考虑转向纠偏。加速度零偏、车身俯仰、振动、转弯时传感器偏离车体中心等因素都会导致积分漂移。仅凭 IMU 不能可靠地区分匀速与静止，里程和到达状态均需要实车核对。

左绕后若仍直行，请同时看 `rejoin_right`、`reason` 和 `pass_mm`。其中 `pass_mm` 从绕障后直行路径开放时开始计量。等待时间不足为 `pass_time`，累计不足 350 mm 为 `pass_distance`，回转空间不足或未知为 `rejoin_unsafe`，仅连续避障模式仍会因侧面存在障碍物轮廓报告 `side_echo`。解除绕行后，`settling` 表示等待电机恢复，`goal_band` 表示航向误差在允许范围内，`goal_turn_blocked` 表示朝目标转向的路径不可用。

起步前进入 `wait_clear`。停稳时结合当前和最近两圈扫描，要求两圈独立的判定一致，且最新一圈也确认所选路径可通行。单圈缺测时保持车轮停止并等待，连续 2 秒仍不能确认则报告 `scan_unknown`。有明确障碍且没有可选路线时报告 `blocked`。

**在 `blocked` 状态下小车可自行重新起步。** 电机停止，雷达继续扫描，保留原目标和估算位置。每圈独立评估直行、左转、右转，连续两圈新扫描选中同一条可通行路径即可恢复。即使正前方仍受阻或障碍总角宽达到 25°，也可以沿可通行的转弯轨迹起步。两侧均可行时优先选择占用角度较小的一侧。重复帧不计数，方向改变或没有确认可通行的路径会重新计数。需要先标定车头方向的定点任务仍需直行标定空间。停车等待不计入定点导航的无进展超时。需要靠近或搬动小车时先发 `avoid stop` 取消任务。手动停止、雷达掉线或所需 IMU 掉线后不会自动重启。

起步后使用最新扫描检查路径，数据不足时停止驱动。

雷达上报了某个角度的采样、距离字段为 `0` 时，规划按该方向前方 **1 m** 内未发现障碍处理。有有效回波时采用同一角度格的最近实际距离。整圈内未收到采样的方向按缺测处理，连续缺测不超过 4° 且两端都有可用距离时，按较近一端检查净空。1 m 是避障前视假设，`lidar frame` 仍导出原始角度格距离，零值保留。

`avoid start` 和 `avoid goto` 启动后，电脑 USB-TTL 会每约 200 ms 自动收到一条 `DATA AVOID_DECISION`。状态或所选动作改变时提前发送，停车后发最后一条。`frame` 和 `age_ms` 表示参与判定的雷达帧及其年龄。`source=history` 表示起步判定结合了最近几圈扫描。

例如 `straight=blocked@+8deg:echo=30.0/30.9cm` 表示右前方 8° 的回波是 30.0 cm，该方向的直行安全包络要求 30.9 cm，因此拒绝直行。0° 为车头方向，正角在右、负角在左。`left`、`right` 是两侧绕行轨迹的判定，`action` 是实际下发的动作。`clear` 表示可通行，`unknown` 表示扫描不足。`gap` 表示无采样且邻格不足以确认净空，`no_return` 表示有采样但未收到回波，`interpolated` 表示使用邻格估计，`history` 表示合并后的距离上限。`rejoin_left` 或 `rejoin_right` 出现时表示正在检查转回原方向的轨迹。

用 `avoid status` 查看状态、模式、估算距离和 `scan_period_ms`。行驶中每圈重新选路，C1 典型约 100 ms 一圈。两侧目标占空比持续生效，直到目标变化或停车，超过 250 ms 没有新扫描会停车。直行、转弯和回正统一使用 1444a12 的 MX1919 驱动。避障首次起步或从 `blocked` 恢复时，在允许输出的首个电机控制周期直接使用目标占空比，仍保留正反转换向保护。行驶中非零目标每 10 ms 调整 1 个百分点，外轮从 35% 到 100% 约需 650 ms，目标为 0 的内轮切到滑行。`avoid stop`、`car stop`、`stop`、`!` 和 `lidar stop` 都能结束避障。手动 `car` 指令也可以接管车轮。

避障按车长 250 mm、宽 200 mm，雷达沿中线安装于距车头前沿 50 mm 处、0° 朝前来计算。起步、直行、左右转弯和绕回目标只使用车头 ±60°（包含边界）。扇区外的遮挡不参与决策，原始雷达整圈数据仍可导出。车身侧后方存在盲区，转弯时无法确认这些区域的净空。

避障规划仅使用前方 ±60°。同一圈 ±3° 内有另一个距离相差不超过 100 mm 的有效近点时，立即采信。孤立点需要上一圈在 ±3° 内也有相近回波，两圈帧号必须连续且间隔不超过 250 ms。重复帧不计数。距离不超过 250 mm 或进入车辆当前安全范围的点直接参与碰撞检查。未确认的孤立点不参与选边、角宽或路径碰撞判断，相关路径证据可显示为 `filtered`。原始雷达数据不变。持续出现的固定反射仍可能触发避障。

每圈重新检查回波，斜距超过 1000 mm 的物体不参与选边、角宽和转弯边缘判断。路径净空最多计到 1 m，串口用 `far` 标识超出范围的回波。物体进入 1 m 范围（含边界）后当圈纳入判断（`OBSTACLE_RANGE_MM`）。将相邻距离差不超过 100 mm 的真实回波分组，允许中间连续缺失最多 4 格（4°）。超过 1 m 的真实回波会分隔两个近处物体。按每组首尾方位之差计算总角宽，跨 0° 连续计算。串口的 `span_deg` 和 `center_deg` 是选中障碍的角宽和中心方位，正角在右。检测到挡住行驶路线的障碍达到总角宽 25°（`TURN_SPAN_DEG`）时提前选边绕行。无清晰边缘的远处背景和目标以外的回波不触发提前转向。直行几何检查显示 `clear` 时也可能因角宽触发转弯。

串口 `DATA AVOID_DECISION` 中的 `reason` 可用于区分转弯原因。转弯时，`span` 表示前方障碍的角宽触发绕行，`blocked` 表示直行轨迹受阻，`edge` 表示仍需避开侧前方的障碍边缘，`gap` 表示直行扫描不足。`goal` 和 `heading` 分别表示定点导航和连续行驶的航向修正，可配合 `avoid status` 对照当前航向与目标航向。转弯时的 `reason=blocked` 与停车等待的 `state=blocked` 含义不同。

25° 指两边缘之间的总夹角，例如左 10° 到右 15°。初次选边时，分别统计左前、右前 1 m 内有真实回波的角度格数（每格 1°，0° 不计入任一侧）。优先选择占用角度小且转弯轨迹可通行的一侧。相同时比较转弯净空，再参考障碍中心。串口 `occ_lr=20,34` 表示左侧占用 20 格、右侧 34 格。

转弯期间每圈复查。右转检查左前方和正前方，左转检查右前方和正前方。在 1 m 内，回波到车身纵向中心线的横向距离小于 120 mm（车身半宽 100 mm 加侧向留距 20 mm，无额外侧向余量）时，`edge_near=1`，当前转弯轨迹仍可通行就继续转。横向距离为斜距乘以方位角正弦的绝对值。通道打开后恢复直行，期间每帧仍检查新障碍。

绕行时保持原转向。若另一侧可通行，且当前转向的 15° 轨迹受阻，或两侧都可行但另一侧占用至少少 5°，连续 4 圈满足条件才换向。重复帧不计数，跳帧或优势消失时重新计数。直行通道打开后可以直接恢复直行，无需等待换向计数。

换向确认期间，原方向 15° 转弯轨迹可通行时继续沿原方向转弯。若原方向受阻，优先走可通行的直线。没有可确认的过渡路径时停车保护，进入相应的停车状态。

串口 `pwm=L,R` 是打印时驱动已施加的左右占空比，不代表轮速。动作切换时可能仍是上一控制周期的数值。`yaw_cdeg` 为 IMU 相对转角，除以 100 得到度数，仅在 `yaw_valid=1` 时有效。`votes` 为连续换向确认圈数，计数改变时立即尝试输出。`reason=switch` 表示已确认换向。

障碍物暂时离开视野时不立即转回。IMU 模式从恢复直行开始至少保持 300 ms 且估算前进 0.35 m，纯雷达模式用 1.8 s 代替里程判断。`avoid goto` 会检查朝目标方向的回转轨迹。侧面仍有回波时，只要回波不妨碍通行，就允许回转。回转过程中每圈重新检查转弯时车身扫过的区域，检查范围按最大 105° 转弯计算。若回转受阻或数据不足但直行安全，先保持直行，等待重新确认。`avoid start` 仍要求绕行侧障碍物轮廓消失后才恢复原航向。普通航向修正预估 0.20 s 的转向惯性，转为直行后留 450 ms 给电机恢复占空比。上述值用于模拟，需按实际底盘标定。仅用前方视野无法保证恒定的侧向间距。窄障碍仍受车身几何检查保护，直行前瞻 135 mm，转弯检查接下来 15°，直行和转弯的碰撞检查均使用 120 mm 横向半宽。纵向仍保留 100 mm 留距和直行 20 mm、转弯 5 mm 余量。直行左右轮各 35%。左绕为左 0%、右 100%，右绕为左 100%、右 0%。实车转弯半径和停车滑行距离需验证。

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
