# 两次测点、自动避障、红盒抓取与返航

三块板用同一版协议。魔杖只测两次地面，小车先按坐标避障，近处由视觉和雷达控制最终接近。摄像头确认抬起盒子后，小车带着盒子驶回出发点附近。全程无需第三次指向或启动单独的 `avoid start`、`vision start`。

## 分工和程序入口

分别下载 [misson-wand](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-wand/misson.md)、[misson-car](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-car/misson.md) 和 [misson-pi](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-pi/misson.md)。下表中的目录名是建议的本地文件夹名。树莓派同学可以只下载 [三板任务 U 盘包](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-pi/vision/mission-pi.zip)。

| 目录 | 使用的工程 | 编译或启动 |
| --- | --- | --- |
| mission_wand | misson-wand 分支，进入 wand-bench，使用 STM32F103C8T6 | `pio run -e mission_f103`，产物在 `.pio/build/mission_f103/firmware.bin` |
| mission_car | misson-car 分支的整车工程，STM32F407ZGT6 | 依次运行 `cmake --preset Release`、`cmake --build build/Release -j 8`，产物在 `build/Release/car_and_arm.hex` |
| mission_pi | misson-pi 分支 | 进入 `vision/树莓派` 或解压新版 U 盘包，运行下文的 Python 命令 |

魔杖、树莓派仓库根目录继承了别的 STM32 工程，请勿把这些根目录工程烧到任一板子。F103 可用 `pio run -e mission_f103 -t upload`，也可用 STM32CubeProgrammer 将对应 BIN 写到 0x08000000 并校验。F407 用 STM32CubeProgrammer 选择 ST-LINK、SWD、整车 HEX，写入并校验。烧录、换线时先断开电机和舵机的动力电源。

## 树莓派同学

1. 将 `mission_pi/vision/mission-pi.zip` 整包解压到新目录。停掉旧版跟踪和转发脚本。使用之前能跑红盒识别的 Python 环境，确保硬件串口已启用、串口登录控制台已关闭，当前用户可访问 /dev/serial0 和 /dev/video0。
2. 进入解压出的 mission-pi 目录。保留两个 JPG 的原文件名。已有 OpenCV、NumPy、pySerial 时直接运行最后一行。若只缺 pySerial，可用包中的 wheel 离线安装。包内没有 OpenCV 和 NumPy 的离线安装包。
3. 相机采用原有的 640×480 MJPEG 输入，顺时针旋转 90° 后画面应直立，能够看到竖放盒子的图案面、两侧夹爪和一小块静止背景。图像仅在树莓派一侧处理，标准输出保留 JSON，串口只传数字结果。

```sh
python -c "import cv2, numpy, serial; print(cv2.__version__)"
# 仅当缺少 pySerial 时安装
python -m pip install --no-index ./pyserial-3.5-py2.py3-none-any.whl
python track_red_box.py --mission --uart /dev/serial0
```

若之前标定过 `--center`、`--hfov`、`--flip`，继续沿用。默认中心偏移为 0，水平视场角为 48°。先把盒子摆在车头右边，确认 P1 的 x 和 bearing_ddeg 为正，反了才用 `--flip`。检查日志中 ack 为 true、phase 随小车变化。旧包 red-box-pi.zip 或漏掉 `--mission` 会发送 V1，无法参与本任务。

### 只读调试和开机运行

任务串口一直用 GPIO14/15 和 /dev/serial0。每帧标准输出 JSON 包含识别状态、角点、偏差、阶段、proof、实际发送的 uart_tx、实际收到的 uart_rx 和校验结果 ack。报文显示时省略 CRLF。ack=false 表示本帧未得到有效确认，此时 phase 可能是上次的值。仅想看 P1 文本时，可将另一只 3.3 V USB-TTL 的 RX 旁接 Pi 的 GPIO14 TX、GND 接地，115200 8N1，TX 和 VCC 悬空，保留原 STM32 接线。

**推荐用 USB 网络预览。** 如果这台 Pi 4B 已能通过 USB 网络 SSH 登录，给原来的命令加 `--preview 8765`，或使用下面的自启动服务。在同学电脑上执行下列命令，把用户名和主机名换成实际值。保持此窗口打开，在电脑浏览器访问 http://127.0.0.1:8765/ 。同一局域网的 SSH 也适用。

```sh
ssh -N -L 8765:127.0.0.1:8765 用户名@raspberrypi.local
```

普通 USB 连接不会自动提供画面。Pi 4B 需事先配置 USB-C 的 [USB 网络设备模式](https://www.raspberrypi.com/news/usb-gadget-mode-in-raspberry-pi-os-ssh-over-usb/) 和 SSH。请保证独立运行时有稳定电源，不要使用 USB-A 对 USB-A 直连两台主机。已有可用网络就无需更改系统。若用 SSH 手动启动前台任务，关掉终端可能停止进程，正式运行请使用下方服务。

**如果只能用 COM 口看画面**，可选配独立调试口。Pi 已配置 USB 串口设备模式时用 /dev/ttyGS0，或用两只支持 921600 的 3.3 V USB-TTL，一只插 Pi 的 USB 口，另一只插电脑，接 Pi 侧适配器 TX 到电脑侧适配器 RX，GND 相连，不连 VCC。此时 Pi 上一般为 /dev/ttyUSB0。以下示例假定电脑端是 COM7，实际端口按现场替换。

```sh
# 树莓派上只启动这一个摄像头进程
python track_red_box.py --mission --uart /dev/serial0 --debug-usb /dev/ttyUSB0
# 同学电脑上，在解压目录执行
python -m pip install --no-index ./pyserial-3.5-py2.py3-none-any.whl
python mission_preview.py --port COM7
```

打开同一个本地网址。调试口发送抽样的带图 JSON，终端同步打印对应报文，别再用串口助手占用该 COM。浏览器按原图顺时针转 90°，显示中心线、红盒轮廓、偏差、P1、S1 与抬升状态。超过 2 秒未更新会提示。画面通过独立线程按需抽取最新帧，USB 串口模式帧率受图像大小和带宽限制。图像不走小车串口，浏览器无法发控制命令。

**脱离电脑运行。** 先在 Pi 上把解压目录放到本地存储并用普通用户试跑一次，确保有视频和串口权限。退出手动进程，在同一 Python 环境和目录运行以下命令。程序生成 systemd 配置，使用当前用户和当前解释器。若需要额外调试串口或相机校正，把相应的 `--debug-usb /dev/ttyUSB0`、`--center`、`--hfov`、`--flip` 参数也给 make_service.py。

```sh
python make_service.py > mission-camera.service &&
sudo install -m 644 mission-camera.service /etc/systemd/system/mission-camera.service &&
sudo systemctl daemon-reload &&
sudo systemctl enable --now mission-camera.service
systemctl status mission-camera.service
journalctl -u mission-camera.service -f
```

服务已带本地只读预览和每秒一次收发摘要，可随时连上或断开调试。更新文件后用 `sudo systemctl restart mission-camera.service`。恢复手动运行前先 `sudo systemctl disable --now mission-camera.service`。不要同时运行两份进程。

## 接线

串口采用 3.3 V 逻辑、8N1、无流控，发送线接另一端的接收线。各有线通信端共地。两只 Zigbee 模块配成同信道互通的透明串口，**两边都要接收发两根线**。

| 主板 | 板端引脚 | 连接 |
| --- | --- | --- |
| F103 | PB10 TX、PB11 RX | 魔杖 Zigbee RX、TX，9600 |
| F103 | PA9 TX、PA10 RX | 测距模块 RX、TX，9600 |
| F103 | PA2 TX、PA3 RX | 调试 USB-TTL RX、TX，115200 |
| F103 | PB6 SCL、PB7 SDA | MPU6050 和 BMM150 共用 |
| F103 | PA4、PA5、PA6、PA7 | 键 1、2、3，低电平有效蜂鸣器。按键松开低、按下高 |
| F407 | PC12 TX、PD2 RX | 小车 Zigbee RX、TX，9600 |
| F407 | PD5 TX、PD6 RX | Pi GPIO15 RX 物理 10 脚、GPIO14 TX 物理 8 脚，115200。Pi 6 脚为 GND |
| F407 | PB10 TX、PB11 RX | 电脑 USB-TTL RX、TX，115200 |
| F407 | PC10 TX、PC11 RX | RPLIDAR RX、TX，460800 |
| F407 | PB6 SCL、PB7 SDA | MPU6050 |
| F407 | PF1 SCL、PF0 SDA | BMM150，地址 0x13 |
| F407 | PB0、PB1 | 左电机驱动 IN1/IN3、IN2/IN4 |
| F407 | PA15、PA1 | 右电机驱动 IN1/IN3、IN2/IN4 |
| F407 | PC0、PC3、PA3、PA5、PC4、PC1 | 机械臂 P1 至 P6，P6 为夹爪 |

## 不接电脑的现场流程

小车 F407 根据 Zigbee 测点、MPU6050、BMM150 和树莓派的红盒观测计算当前航向和导航路线。魔杖 F103 独立处理两次姿态和测距。Pi 只处理图像、回传红盒观测和抬升证据，不负责标定。电脑可以全程拔掉。树莓派的视觉进程需已运行，解压程序本身不会设置系统自启动。旧工具 calibrate_mount.py 只供离线对比，正常使用跳过它。

1. 使用配套的 F407 和 F103 固件，保持魔杖开机，树莓派运行上面的带 `--mission` 的命令。实车测试选平坦场地，清空夹爪和车轮运动范围，保持雷达扫描面能扫到红盒。场内只放一只同图案红盒。
2. 对准车身中心正前方 150 mm 的地面 A，短按键 1，松手后保持稳定约半秒，等一声。小车使能关闭状态下的机械臂并输出零位，此时车轮不动。小车无需转圈标定，起步时红盒可以完全在相机视野外。
3. 保持激光发射口位置不变，60 秒内转向红盒底部中心附近的地面 B，短按键 2，松手后稳住约半秒。两次均采 5 次姿态，至少 4 次有效。测量和方向检查通过后自动开始坐标避障，无需发串口命令。
4. 魔杖响两声表示近处视觉接管。确认抬起后，返航和到家各响一声。行驶或抓取期间按键 3 取消。故障响三声。停止时机械臂保持输出。手动调试时仍可在电脑发 `!` 急停。
5. 到家停车后托住盒子，手指避开关节，按住键 3 至少 2 秒再松开，夹爪约用 1.5 秒张开。仅成功到家且机械臂仍在标准抓取结束姿态时接受。若无线丢包可重试。确认已经松开后长按键 1 五秒清掉两点，开始下一轮。故障或取消后若机械臂不在零位，应先支撑并卸载，排查原因再复位。

### 小车磁力计安装与航向

- 小车 BMM150 水平安装，**+Y 轴朝车头，+X 轴朝车身右侧**。传感器 +X 轴在车头顺时针 90°，固件已按此换算。上电后直接测 A 和 B，无需转圈、站到车后、预先看到红盒或用电脑下指令。车头可朝任意方向。
- 默认 `mount=0` 且 `model=y_forward`。F407 使用出厂补偿后的磁场分量，车体前向取 Y，左向取 −X，按 `atan2(−X, Y)` 计算从磁北顺时针量起的车头航向。`mag` 的 field_nt 保持传感器原轴顺序，heading_cdeg 为换算后的车头航向。`mission heading` 中的 x_offset_cdeg=9000 说明传感器 +X 朝右，trim_cdeg 默认 0，无需再加减 90°。旧版写入 Flash 的安装参数不会被读取或改写。魔杖仍按自身安装关系解算光束的磁北、磁西和向上分量。
- 出发前和确认抓取后，车先等 450 ms，再用 8 个不同时间戳的有效读数做圆周平均。水平磁场小于 5 µT、过期或无效的样本不参与计算。4.5 秒内未得到足够读数报 compass_timeout，方向波动过大报 mag_unstable。两种情况都保持停车。稳定的磁干扰仍可造成系统偏差，安装时请远离电机、舵机和大电流线。
- 用 `mission heading` 可选检查当前航向，map_cdeg 除以 100 是角度。车头向右转 90°，数值应增加约 9000，满 36000 回绕。若变化方向相反，检查模块是否翻面或 +X 朝左。
- MPU6050 仍会在导航中自动测重力、陀螺仪零偏和前进轴。它与车上 BMM150 的水平夹角无需相同。魔杖自身换装后的维护设置与小车航向独立。

### 魔杖更换安装时的独立设置

沿用原魔杖装配（杖头沿 MPU 的 −X，BMM 保持原方向）可以先用已有台架参数。若杖头、MPU 或磁力计重新安装，F103 需要知道激光轴在传感器中的方向。仅凭任意两个未知地面点无法求出它。以下是可选的一次性维护操作，正常任务不执行。

1. 按住键 3 给魔杖上电，听到两声再松开。此模式不发小车任务。每个姿态短按键 1 后保持静止约 2 秒，F103 自动采 10 组加速度和磁场。
2. 保持杖头水平、同一面朝上，任意方向为第一点。每次从上方看顺时针转 90°，共采四个姿态。单个点成功一声，第四点两声。
3. 杖头竖直向下，绕杖轴从上方看顺时针每次转 90°，再采四个姿态。两组起始方向都可以任意。成功四声后自动保存，断电仍可用。三声表示读数不稳定或整组检查/写入失败，可检查后重试。等待采样时按键 3 可退出。
4. F103 从两组磁场圆的法向量和加速度方向解出三维旋转、磁场固定偏置及光束方向。正常测量时将磁场转到 MPU 轴系，根据当时重力方向投影，输出磁北、磁西、向上坐标。无需和小车同时摆放。

### 平面坐标计算

记两次激光斜距为 dA、dB，光束单位向量为 uA、uB。地面位移 (dx,dy) 取 dB·uB − dA·uA 的前两项，第三项应接近 0。车头顺时针角为 h，A 相对车心的前、左偏移为 f、l。小车要走的前向和左向分量分别为

```text
X前 = f + dx cos(h) − dy sin(h)
Y左 = l + dx sin(h) + dy cos(h)
```

车头不必对着魔杖或目标。A、B 两次测量之间要尽量绕同一个出光口转动魔杖。若出光口发生平移，差向量会漏掉这一段平移量。两次指向无法同时确定任意移动的出光口和未知的传感器外参。固定偏置校正也不能消除舵机电流变化、附近铁件或场地差异导致的磁场变化。

## 为什么视觉能修正 MPU 误差

- **heading 和 out**。根据方向参照计算目标坐标，自动执行导航。若车头朝磁北、A 正前 150 mm、B 在 A 正北 2850 mm，小车目标为 (3000, 0) mm。
- **坐标避障**。沿用 avoid goto 的 MPU 积分、起步辨向和雷达路径选择。起步辨向 40/40，常规直行 35/35，左绕 0/100，右绕 100/0，数值顺序为左、右 PWM 百分比。初次未标定前进轴时可能先短直行。到目标还有 1.1 m 时不会自动停，未看见红盒就继续按坐标避障。若先进入估算终点半径 220 mm 则刹停，进入 near 等待最多 15 秒。没有红盒不伸臂。导航本身仍可能因阻塞、雷达断流或无进展而停车。
- **接管判据**。需要连续 3 帧完整红盒，单帧年龄不超过 250 ms，目标角度附近有相邻一致回波。通常要求剩余坐标距离 ≤1100 mm 且雷达测距 ≤1350 mm。若积分把剩余距离估大，盒宽至少 50 px 且同方向回波 ≤850 mm 也可接管。通道上 900 mm 内有明显更近的回波时先继续避障。雷达只测距离，无法识别物体，避免在盒子前放与它重叠的障碍。
- **dock 和 baseline**。接管时停车，等待 300 ms 后采集新图。此后由画面左右误差定转向，雷达定距离，旧的积分终点不再控制行驶。视觉细调使用 0/60 或 60/0 短脉冲，直行 35/35，近端点动。原抓取中心在雷达前 130 mm，盒厚 26 mm，故前表面距雷达目标是 130 − 13 = 117 mm。对中误差不超过半幅的 3.5%，正前与目标方向均在 117 ± 8 mm 内，停车至少 450 ms 并通过 3 轮稳定检查。Pi 记录静止盒子的位置，车端再用 3 帧基准和正前雷达复核后伸臂。
- **pick、lift 和 verify**。树莓派用两张原版参考图和光流跟踪红盒。夹爪上抬时，盒子中心上升至少 24 像素且达到原高度的 14%，盒外侧至少 4 个特征点同步上移，背景稳定，连续 3 帧才记为已抬起。F407 要在抬升阶段收到证据，并在动作结束后再收到 3 个新确认包。已确认抬起后允许盒子移出画面，若看到盒子回落则清除确认。单独丢失目标、空爪抬升、舵机动作结束都不能触发返航。若整个抬升过程被遮挡、夹爪无纹理或背景太空白，可能无法确认。离开画面后掉落无法检测。
- **home_fix、back 和 done**。以 B 点重新估计车体位置，用小车 BMM150 重新测量磁航向，将起点投影到当前车头坐标，补偿雷达在车心前 75 mm 和目标中心在雷达前 130 mm 的偏移。再次执行避障导航，估计到起点 180 mm 内停车。该半径是软件判据，无法保证实际误差小于 180 mm，也不要求车头恢复原朝向。

## 小车 USB-TTL 调试

串口助手选择 115200、8N1、文本接收。连接后自动输出，无需先发命令。发送查询指令时末尾加真正的 CRLF。调试信息只发送到 USART3，优先处理命令和停车，忙时可能丢弃部分日志。

- 键 1 后 `DATA POINT name=A` 表示魔杖指到的地面点。可解算当前航向时还会发 `CAR_EST`，按默认 A 在车心前 150 mm 换算出车心在地面的投影。航向暂不可用时只报告测点。
- 键 2 后 `TARGET` 为目标旁地面点。确定航向后 `CAR` 为修正的起始车心，`DATA ROUTE` 给出车头 heading_cdeg、相对车头的前进和左移毫米数、距离和左转为正的目标夹角 turn_left_cdeg。返程会输出新路线。
- 所有 POINT 以最初的魔杖出光口为原点，north_mm、west_mm、up_mm 向磁北、磁西、上为正。horizontal_mm 为水平距离，slant_mm 为斜距。az_cdeg 是从磁北顺时针的百分之一度，N、E、S、W 分别为 0、9000、18000、27000。dir 取八方位。正下方时 az_cdeg=-1、dir=NA。pitch_cdeg 为仰角，向下为负。例如 `horizontal_mm=1000 slant_mm=1414 az_cdeg=9000 dir=E pitch_cdeg=-4500` 表示向东 1 m、向下 1 m。
- `DATA STAGE` 记录阶段切换和原因。约每 500 ms 输出 STEP，导航时附加 CAR_ODOM，为基于 MPU 积分的车心估计。返航位置以视觉停车点重新估算。它不跟踪移动后的魔杖。remaining_mm 和 pi_age_ms 为 -1 表示当前不适用或未收到本任务的相机帧。对接时输出 DATA VISION 的实时方向、毫米距离和 PWM。
- 正常顺序为 ready → heading → out → near（可跳过）→ dock → baseline → pick（含 lift）→ verify → home_fix → back → done。若出现 fault，查看 reason。


| 指令 | 用途 |
| --- | --- |
| `mission points` | 重看当前或上次任务的起点和目标。复位后清空 |
| `pi on`、`pi off` | 开关小车串口上的树莓派 P1 原文转发，默认关 |
| `mission heading` | 读取实时车头航向。磁场无效、过弱或过期时返回 ERR MAP_FIELD。`mag` 仍保留传感器原始方向 |
| `mission status` | 看 id、state、reason、目标、估算剩余距离、航向、lock、handoff_mm、proof、lift_seen。handoff_mm 是接管判据的回波，接管后用 vision status 看实时距离 |
| `mission config 0 150 117` | 任务前配置车头磁航向修正量（百分之一度，顺时针为正，±18000）、A 点前移量（±500 mm）、停车距离（105 至 130 mm）。可在最后加 A 点左移量（±500 mm，默认 0）。例如 `mission config 0 0 117 -150` 表示 A 在车心正右侧 150 mm。复位恢复默认 |
| `zigbee status`、`pi last` | 分别检查魔杖和相机最新一条报文 |
| `avoid status`、`vision status`、`arm status` | 分别看导航、视觉停车、舵机命令角度。舵机没有角度反馈 |
| `mission stop` 或 `!` | 取消任务或急停 |

`ref=y_forward` 表示已用小车磁力计确定起始车头方位。航向修正量默认保持 0。测量 B 时应尽量接近红盒底部中心。

## 协议与故障

传输 ASCII，每行正文后接一个空格、四位大写十六进制 CRC 和 CRLF。CRC-16/CCITT-FALSE 初值 0xFFFF，多项式 0x1021，仅覆盖正文。W1、C1 走 Zigbee，P1、S1 走树莓派串口。以下是正文格式，距离为毫米。

```text
W1 id A mount_tag px py pu
W1 id B px py pu bx by bu
W1 id U
W1 id H
W1 id X
C1 id phase reason
P1 id seq lock x bearing_ddeg width_px age_ms proof
S1 id seq phase
```

- W1 的 P 为魔杖相对 A 的位置，B 为目标相对 A 的位置，默认按磁北、磁西、上排列，单位毫米。A 预约时提前发送 P，B 中 P 必须一致。车端兼容旧版短 A，旧版只能在 B 到达后显示坐标。旧版 C 不触发任何动作，旧版 R 和 B 按相同坐标处理。B 出发，H 心跳，X 取消，U 到家松爪。约 300 ms 重发未确认请求或心跳，车端约 400 ms 回状态。重复 B 不会重启。魔杖断联超过 3 秒车端停车。
- Pi 起初使用 id=0 询问当前任务，随后使用 S1 回送的 id。seq 为相机帧号低 16 位，丢弃重复和倒序。lock 为 0 丢失、1 部分、2 完整。x 是相对画面半宽的千分比，右正。bearing_ddeg 为十分之一度，右正。proof 为 0 无、1 静止基准、2 已见抬升。P1 一问一答，绝不重发旧方向。参考完整行 `P1 42 7 2 0 0 120 40 0 41AC` 及 `S1 42 7 out BF79`，传输时末尾另加 CRLF。
- 常见故障包括 point_geometry（测点高度或位移异常）、compass_timeout 或 mag_unstable（磁场不可用或不稳定）、box_missing（到估计终点后仍未接管）、camera_lost（抓取流程超过 1.2 秒无有效相机通信）、baseline_timeout（对中后基准或雷达复核失败）、pickup_unconfirmed（动作完成后 5.5 秒内未确认）。故障后先读状态再清除测点。动力测试前需核验方向和夹爪行程。
- 验证范围为固件编译、主机模拟传感器与串口、参考图和合成图像运动测试。未替代三块实物板的联调。
