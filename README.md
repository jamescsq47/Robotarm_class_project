# 绕障后识别并抓取红盒 · Raspberry Pi 4B

配套 STM32F407 的 `avoid goto X Y pick`。相机从起步前就持续工作。盒子被遮挡时，树莓派照常发送 `lock=0`，让车知道相机在线。盒子出现后，树莓派发送左右偏差、角度和宽度，由 STM32 结合雷达决定什么时候从避障切到视觉抓取。树莓派不会直接控制电机或机械臂。

识别和通信沿用 [raspberry-pi-vision 的 fe58d25](https://github.com/jamescsq47/Robotarm_class_project/tree/fe58d25/vision) 中的四个 Python 模块，入口是 **track_red_color.py**。它按面积选择符合条件的红色区域。请竖放红盒，清走容易混淆的红色物品，尤其避免大红色障碍物。

## 1. 拷贝到树莓派

可在电脑上[下载这个分支的 ZIP](https://github.com/jamescsq47/Robotarm_class_project/archive/refs/heads/goto-pick-pi.zip)，解压后将包含 README.md 和 vision 的那层目录通过 U 盘拷到树莓派家目录，命名为 `goto_pick_pi`。不要只拷入口脚本。也可以在树莓派终端直接运行

```bash
git clone --branch goto-pick-pi --single-branch --depth 1 https://github.com/jamescsq47/Robotarm_class_project.git ~/goto_pick_pi
```

已有同名 Git 工作区时可在该目录执行 `git pull --ff-only`。电脑预览也请用这个分支的版本，旧版会连接旧脚本目录。

## 2. 环境与接线

已跑通过同款 USB 摄像头的同学可以沿用原有 Python 环境。全新 Raspberry Pi OS 使用系统 Python 3，联网一次安装

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-serial
sudo raspi-config
```

在 Interface Options 的 Serial Port 中关闭串口登录终端、启用串口硬件，按提示重启。USB 摄像头应支持 V4L2 的 640×480 MJPEG，脚本打开设备 0。检查 `ls -l /dev/video0 /dev/serial0`。遇到权限不足可用 `sudo usermod -aG dialout,video "$USER"` 后重新登录。

| 树莓派 40 针座 | STM32F407 |
| --- | --- |
| 物理 8 脚 GPIO14 TXD | PD6，USART2 RX |
| 物理 10 脚 GPIO15 RXD | PD5，USART2 TX |
| 物理 6 脚 GND | GND |

两板独立供电，信号为 3.3 V TTL，115200、8N1，无流控。接线时先断电。电脑串口助手使用 STM32 的 USART3，独立于树莓派串口。

## 3. 运行

先关掉旧版跟踪脚本和电脑预览。一个进程独占相机和串口。先在树莓派做无车轮动作的检查

```bash
cd ~/goto_pick_pi
python3 -m unittest discover -s vision -v
cd vision/树莓派
python3 track_red_color.py --frames 30
```

测试会模拟丢应答，测试期间出现一次空应答属于预期。实际采集时遮住目标应显示 `missing`，完整入画显示 `locked`，碰边显示 `partial`。面向画面时盒子在左侧应为负偏差，右侧为正。默认按摄像头安装方向顺时针转 90°，转正后宽 480 像素，水平视场 48°。保持实车验证过的安装方向，避免重复旋转。

**正常运行**，在树莓派执行以下命令，保持进程运行

```bash
cd ~/goto_pick_pi/vision/树莓派
python3 track_red_color.py --uart /dev/serial0
```

主程序会打印 JSON，串口日志每秒左右打印一次收发情况。如果沿用原来本地安装的依赖，可在启动前将原来的 deps 及 owlvit/packages 的实际路径加入 PYTHONPATH。此模式无需电脑预览。联调结束先让车停止，再按 Ctrl+C 关闭程序。

**可选电脑预览**，和上面的正常运行方式二选一。用带 Tk 的 Windows Python，配置好 OpenSSH 密钥登录，手动执行一次 `ssh pi@10.12.194.1` 确认主机身份和免密连接。地址和用户名按实际修改。在电脑上这个分支的根目录执行

```powershell
python -m pip install opencv-python numpy pillow
python .\vision\电脑端\red_box_live.py --pi-red --uart --host pi@10.12.194.1
```

此命令通过 SSH 启动树莓派脚本，显示画面、识别框、帧号和应答状态。树莓派的 `--preview` 会向标准输出写二进制视频流，只给预览工具调用。预览连接断开可能中断识别，请先停车再关窗口。

## 4. 交给小车同学启动

先在树莓派端确认 `uart b'V1 ...' -> b'OK V1 ...'` 中帧号对应且持续变化。起步前看不到盒子也应持续有应答。电脑串口助手接车的 USART3，ASCII 文本，115200、8N1，每行加 CRLF。以下以正前方约 3 米为例，**逐行发送**，使能前确认机械臂能安全移动，启动前保持车静止、留足空间。

```text
ping
pi last
arm enable
arm status
avoid goto 3000 0 pick
```

确认 `pi last` 有 V1，手臂已使能且空闲、各关节软件角度为零再发最后一条。若上次已抓取，先取下物品，再 `arm reset` 并等回零结束。坐标单位为毫米，X 向前，Y 左正右负。例如 `avoid goto 3000 500 pick` 表示约前方 3 米、偏左 0.5 米。省略 `pick` 只避障。联合指令要求这次的新 STM32 固件。

收到 `OK FETCH` 后可查 `fetch status`、`vision status`。导航时由 MPU6050 和雷达绕障。看到红盒并确认路径畅通后停车复核，再靠相机对准、雷达测距，默认目标 107 mm。若到达估算位置仍看不到盒子，车停在 `wait_box` 等待。用 `fetch stop` 取消，紧急停车发 `!`。动作完成显示 `done`，需现场确认是否夹住。

## 5. 排查

| 现象 | 检查项 |
| --- | --- |
| `ERR PI_OFFLINE`、`no_ack` 或 `pi last` 为空 | 确认带了 --uart，检查串口登录终端、设备占用、TX/RX 交叉、共地及 STM32 固件。电脑 ping 只证明 USART3 正常 |
| `lock=0` 但有 ACK | 串口已通。检查遮挡、光照、红色区域和相机朝向 |
| `lock=1` | 红色框触边。首次接管需要完整入画，已锁定后的近处允许部分出画 |
| `age=999` | 图像时间戳无效或延迟过大，检查 V4L2 摄像头及系统负载 |
| `path_blocked`、`wait_range`、`size_range` | 检查前方障碍、雷达扫描高度、是否选中了其他红色区域，以及拍摄分辨率 |

协议为 ASCII `V1 seq lock x bearing_ddeg width_px age_ms CRC16` 加 CRLF。序号按 16 位回绕，x 为半幅宽度的千分比，角度单位为 0.1°，二者均右正左负。CRC 用 `binascii.crc_hqx(body, 0xffff)`，body 截至 age_ms。STM32 回 `OK V1 seq` 表示收到合法报文。
