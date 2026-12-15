# 红盒视觉抓取联调

树莓派负责识别，STM32 负责转向、雷达测距、停车和抓取。画面留在视觉端。电脑仅用 USB-TTL 给 STM32 发指令。

## 给树莓派同学

### Windows 实时预览与联调

本次实车使用 `track_red_color.py`。树莓派解压目录为 `~/vision/usb-9660638/red-box-pi`，电脑端使用已核验主机密钥的 USB SSH 连接。电脑需要 Python、OpenCV、NumPy 和 Pillow。在仓库根目录运行以下命令之一。

```powershell
python vision/电脑端/red_box_live.py --pi-red
python vision/电脑端/red_box_live.py --pi-red --uart
```

第一条只预览。第二条同时发送视觉数据，先确认 STM32 处于观察模式。树莓派执行 `python3 track_red_color.py --preview --uart /dev/serial0`，终端按秒记录发送和应答。实时模式只保留最新待发帧，无应答时仍继续发送。检查 `OK V1` 后的帧号与发出帧号一致。窗口显示的锁定状态和最近一次串口应答可能来自不同帧。SSH 断开后需重新启动预览。

颜色模式在旋转后选择最大的合格红色连通区域。矩形任一边触及图像边界时上报 partial。没有触边时上报 locked，可能选中场地内其他红色物体。对照实际画面确认目标。

### 在树莓派终端单独运行

本机已部署到 `~/vision/usb-9660638/red-box-pi`。进入目录后，`sh demo.sh --frames 30` 仅检查相机与 SIFT。加 `--color` 改用最大红色区域，适合单个红盒且背景无其他红物的场景。两种模式默认顺时针转 90°，原倒装可用 `--rotation 270`。加 `--raw-jpeg raw.jpg --jpeg result.jpg` 可同时保存最后一帧的原图和标注图。先确认车左侧目标的 offset_x 为负，右侧为正。

确认接线并让 STM32 进入 `vision watch` 后，执行 `sh demo.sh --uart /dev/serial0`。脚本加载板上依赖并将参数传给 track_red_box.py。颜色模式需显式加 `--color`，它也会把其他红物当作目标。连续五次无有效应答会退出。不要同时运行两个摄像头程序。

这次更新修正了慢帧被标为未识别的问题。即使采集到发送用了 220 ms，只要识别出完整红盒，报文也应保留 `lock=2` 和位置。串口仍用 V1 协议、115200、8N1。已有可用环境的同学不需要更换识别算法、显示程序、参考图或重装依赖。

**电脑上拉取代码**。在已有仓库里执行下面的命令，然后只把 `vision/red-box-pi.zip` 复制到 U 盘。把压缩包从 U 盘拷到树莓派本地的新目录，进入该目录打开终端。

```bash
git switch raspberry-pi-vision
git pull --ff-only origin raspberry-pi-vision
```

### 已装过上一版

1. 停止旧的视觉或转发进程，激活原来的 Python 环境。解压新版压缩包，取出 `red-box-pi/vision_uart.py`。也可以直接从拉取后的仓库取 `vision/树莓派/vision_uart.py`。
2. 若一直运行 `track_red_box.py --uart`，把新文件放到正在使用的 `track_red_box.py` 旁边，替换同名文件。若用管道转发，替换管道右侧实际执行的 `vision_uart.py`。只选一种发送方式。保留自己的相机配置和显示程序。
3. 进入替换后的目录，运行下方离线自检。第一行显示实际加载的脚本路径。第二行只在本机生成报文，不打开相机或串口，不需要连接 STM32。

```bash
python -c "import vision_uart; print(vision_uart.__file__)"
python -c "from vision_uart import encode; print(encode(dict(sequence=13,state='locked',offset_x=0.25,corners_px=[[0,0],[88,0],[88,110],[0,110]],captured_monotonic_ms=1000),1220).decode().strip())"
```

预期结果为 `V1 13 2 250 64 88 220 7BAE`。第三项应为 2，倒数第二项应为 220。若得到 `V1 13 0 0 0 0 999 ...`，请核对加载路径，确认已覆盖旧脚本。

4. **板子连接后**，小车端先给 STM32 上电。树莓派端用原命令重启，例如 `python track_red_box.py --uart /dev/serial0`。如有 `--flip`、`--hfov` 或 `--center` 参数，请保留。相机和串口各只允许一个采集或发送进程占用。连续 5 次收不到正确应答会退出，检查接线和板子供电后重新启动。
5. 树莓派端确认 `OK V1` 和帧号递增，小车端用 `vision watch` 静态验收，核对 `seq`、`lock`、`age_ms`、`rx_ms` 和 `fresh`。完整识别时应有 `lock=2`，红盒在车右侧时 x 应为正。若画面有框但小车迟迟不动，请同时记录相同帧号的 JSON、V1 发送行和 STM32 状态，方便区分漏识别与传输延迟。发 `vision stop` 退出观察。

### 首次从 U 盘部署

先激活之前能跑红盒跟踪的 Python 环境。压缩包包含程序、两张参考图和 pySerial 3.5 通用安装包，已有 OpenCV 与 NumPy 时可离线执行。未连接 STM32 时先完成安装和上面的离线自检，待两端连接后再运行最后一行。

```bash
unzip red-box-pi.zip
cd red-box-pi
python -c "import cv2, numpy"
python -m pip install --no-index ./pyserial-3.5-py2.py3-none-any.whl
python track_red_box.py --uart /dev/serial0
```

如果屏幕上持续出现 `OK V1` 和递增的帧号，说明 STM32 已确认收到数据。JSON 保留在标准输出供显示程序读取。此时小车不会自动起步，请让小车端先发 `vision watch`。按 Ctrl+C 结束。用相同的环境再次运行时只需最后一条命令。

**新系统首次安装**。若没有可用的视觉环境，需联网安装 OpenCV 和 NumPy，或另备匹配树莓派系统及 Python 版本的离线依赖。在解压出的 red-box-pi 目录下执行下面的命令。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python track_red_box.py --uart /dev/serial0
```

### 可选方式，沿用旧版显示流程

若已有程序输出原分支的逐行 JSON，且希望保持原来的识别代码，可单独使用转发脚本。先按上文安装 pySerial，把 vision_uart.py 放到树莓派已有仓库的 vision 目录下。在树莓派上进入该目录，使用已有的 Python 环境执行下面这一行。不要同时启用跟踪脚本自带的串口。

```bash
.venv/bin/python 树莓派/track_red_box.py | .venv/bin/python vision_uart.py --uart /dev/serial0
```

转发脚本只读取原程序的 JSON 行，在标准输出保留这些行，串口日志写入标准错误。原来的显示程序若从管道读取 JSON，可继续接在这一行末尾。两个进程须在同一树莓派上运行以共用单调时钟。禁止向车发送历史日志。若使用自己写的显示程序，也可以在摄像头进程启动时创建一次 `link = VisionUART("/dev/serial0")`，每帧调用 `link.publish(record)`，结束时调用 `link.close()`。类从 vision_uart 导入。

## 接线和相机安装

两条串口均为 3.3 V 逻辑、115200、8N1、无流控，独立供电并共地。树莓派启用硬件串口，关闭串口登录控制台，检查 /dev/serial0 和 /dev/video0 的访问权限。

| STM32 | 对端 |
| --- | --- |
| PD5，USART2 TX | 树莓派 GPIO15 RX，物理脚 10 |
| PD6，USART2 RX | 树莓派 GPIO14 TX，物理脚 8 |
| GND | 树莓派 GND，物理脚 6 |
| PB10，USART3 TX | 电脑 USB-TTL RX |
| PB11，USART3 RX | 电脑 USB-TTL TX |
| GND | 电脑 USB-TTL GND |

限空旷平地、单个静止红盒。竖放并让带白字和图案的正面朝向车。起点允许偏左或偏右，但盒面四角须入画，目标完全在画外时小车原地等待。确认雷达扫描高度能打到盒面，车体和线束不遮挡正前方。摄像头按原分支安装，640×480 MJPEG 图像顺时针转 90° 后判断左右。

## 给小车同学

电脑串口助手选择 USB-TTL，文本发送，每行结尾勾选 CRLF，逐条执行。随时可发单个 `!` 急停。停止机械臂动作后舵机可能仍保持当前姿态。

1. **只检查数据**。先发 `ping`，应回 `OK PONG`。发 `vision watch` 启动雷达和状态上报，不驱动车轮和夹爪。确认 `seq` 递增、`fresh=1`、`lock=2`。盒子在车右边时 x 为正，在左边时为负。若相反，树莓派命令加 `--flip`。若夹爪正对盒子时 x 持续为 30，可在未翻转时用 `--center 0.030` 补偿。默认旋转后水平视场角 48° 是初值，可用 `--hfov` 调整。
2. **标定距离**。雷达中心到夹爪抓取中心 130 mm，红盒厚 26 mm。假设夹爪对准盒子厚度中点，雷达量到近表面应为 130 − 26/2 = **117 mm**。手动将盒子放在这个位置，确认识别持续有效且 `range_mm` 接近尺量值，记下 `width_px`。若近处丢失画面或雷达读数为 0，先调整安装位置。发 `vision stop` 退出。
3. **只跑底盘**。重新从较远处完整入画的位置开始，清空周边，发 `vision dock`。车会转向、直走、点动并停下，成功为 `state=docked`，不会抓取。用尺检查停车后实际距离和左右偏差。若需要修正距离，先用 `vision dock 117` 替换其中的毫米数试验。
4. **完整抓取**。把车移回起点，确保夹爪空载，手离开机械臂行程。发 `arm enable`，舵机可能立即转到记录的零位。发 `arm status`，确认 `state=hold deg=0,0,0,0,0,0` 并目视检查。若之前执行过动作，发 `arm reset`，约 5 秒后再查。发 `vision start`，小车自动对准并停车，确认稳定后只执行一次原机械臂抓取序列。`done` 仅表示动作结束，没有抓力或夹持成功反馈。
5. **查看或中止**。`vision status` 查当前状态，运行时约每 250 ms 自动上报一次。`vision stop` 中止视觉任务。故障停车后查看 reason，排除原因再重新发起，不自动恢复。需要核对原始串口报文时可发 `pi last`。

`vision dock` 和 `vision start` 均支持可选参数 `MM PX`。MM 为雷达到盒子正面的距离，范围 105–600，默认 117。PX 为此距离实测的目标宽度，范围 20–960，省略时不做宽度与距离乘积检查。手臂固定前伸，随意改变停车距离可能抓空。

## 控制与故障判断

- 先确认至少 3 个连续完整锁定帧和两组独立的视觉、雷达数据。按目标方向附近 ±4° 的相邻一致回波测距。转向时外侧轮 60%，内侧轮 0%。偏差绝对值在 200 以内、201～350、351～600、601 以上时，分别计划点动 100、130、180、250 ms。若 MPU6050 检测到已转过预计角度的约 90%，或者新图像显示已居中或越过中心，可以提前停止。静置至少 180 ms 并收到停车后采集的图像，再决定下一次修正。正对后两侧 35% 前进，进入距离目标停车点 220 mm 以内改为短点动。
- 近处允许已锁定目标部分出画。抓取前要求正前方回波和目标方向距离均在目标值 ±8 mm 内，水平偏差不超过半幅的 3.5%（约 8 像素），目标宽度至少 40 像素。车轮停止输出至少 450 ms，再用三组新数据复核距离稳定。开始抓取后即使机械臂遮住镜头也不会再次启动车轮。
- `wait_camera` 或 `acquire_timeout` 时核对帧号、lock、age_ms、rx_ms 和 fresh。`vision_lost`、`partial_far` 时检查跟踪和延迟。起步后漏识别最多容忍连续 5 帧且距最后有效图像采集不超过 250 ms，只有远距离且雷达仍有目标回波的直行可以继续。
- `wait_lidar`、`lidar_lost`、`scan_gap` 时检查雷达出帧。雷达有效期为 250 ms。采样正常但目标方向缺少回波时，完整锁定目标可短时按视觉前进，显示 `echo_forward`。接近抓取点时等待回波。若视觉与雷达同时失去目标，停车显示 `no_echo`。
- `range_jump`、`range_mismatch`、`front_mismatch` 表示距离突然增大或数据不一致，检查是否扫到背景或车体。`too_close`、`off_center` 表示过近或到位时未对正。转向阶段连续 4 秒水平偏差绝对值未改善至少 10 个单位会报 `turn_no_progress`。直行与向前点动阶段连续 8 秒目标距离未缩短至少 20 mm 会报 `no_progress`。转向和前进切换时重新计时。首次等待上限 9 秒，接近阶段总上限 45 秒。

## 串口协议

树莓派发送 ASCII，格式为 `V1 seq lock x bearing_ddeg width_px age_ms CRC16` 加真实 CRLF。示例为 `V1 12 2 -250 -64 88 40 6A52`，STM32 从 USART2 回复 `OK V1 12`。ACK 仅代表收到合法报文。无需传图像。

- seq 为 16 位帧号，允许跳帧和回绕。lock 的 2、1、0 分别代表完整锁定、部分出画、未检测到目标或坐标无效。图像处理慢不会把锁定状态清零。
- x 以半幅宽的千分之一为单位，右正左负。bearing_ddeg 同向，单位为 0.1°。width_px 是旋转后盒面四角的水平跨度。age_ms 为采集到发送的延迟，999 表示延迟至少为 999 ms 或时间戳不可用。STM32 在状态中另报 rx_ms，即距最近一次有效报文的毫秒数。rx_ms 超过 250 ms 或 age_ms 加 rx_ms 超过 500 ms 时，保留原来的 lock 和位置供排查，标记 fresh=0，停止使用该帧控制运动。
- CRC16 使用多项式 0x1021、初值 0xFFFF、不反射、无最终异或，计算范围是 V1 开头到 age_ms 最后一位，编码为四位大写十六进制。逐帧等待应答，不重发旧帧。连续 5 次应答异常时转发脚本退出。

## 固件配套

请使用配套整车固件，`vision status` 的回包应包含 age_ms 和 rx_ms。树莓派使用新包内的 vision_uart.py，替换后重启跟踪进程。仓库根目录保留的独立机械臂工程不适用于整车。
