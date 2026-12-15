# 树莓派端 · 红盒识别与抓取确认

三板任务使用 P1/S1 协议。**只需下载 [vision/mission-pi.zip](vision/mission-pi.zip)**，不需要编译仓库根目录的 STM32 工程。点开文件后选 Download raw file，再用 U 盘复制到树莓派本地。

也可在电脑上执行以下命令，取出 `mission_pi/vision/mission-pi.zip`。

```sh
git clone --single-branch -b misson-pi https://github.com/jamescsq47/Robotarm_class_project.git mission_pi
```

## 树莓派上操作

1. 停止旧视觉程序和串口转发进程。启用硬件串口，关闭串口登录控制台，确认有权访问 `/dev/video0` 和 `/dev/serial0`。Pi 物理 8 脚 TX 接 F407 PD6，10 脚 RX 接 PD5，6 脚接 GND，3.3 V 逻辑、115200、8N1。
2. 将压缩包解压到新目录，进入 `mission-pi`。保留两个 JPG 和所有脚本。优先使用之前能识别红盒的 Python 环境，运行 `python -c "import cv2, numpy, serial"`。若只缺 serial，用 `python -m pip install --no-index ./pyserial-3.5-py2.py3-none-any.whl`。
3. 如果是空白系统，在解压目录执行下列命令。OpenCV 和 NumPy 需要联网安装，或者自行准备适配本机的离线包。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

4. 接好 USB 摄像头，给小车控制板上电。运行下面这一条，保留之前已验证的相机偏移和视场角参数。

```sh
python track_red_box.py --mission --uart /dev/serial0 --preview 8765
```

5. 在 Pi 上打开 http://127.0.0.1:8765/ 。若同学用电脑通过 SSH 登录 Pi，在电脑执行 `ssh -N -L 8765:127.0.0.1:8765 用户名@raspberrypi.local`，再打开同一地址。检查 P1 和 S1 帧号对应、ack 为 true。空闲时 idle 正常。将红盒放在画面右侧，确认完整识别时 lock 为 2、x 为正。
6. 使用魔杖启动任务。夹爪和红盒需要一起进入画面并抬起，才能确认抓取。正式上车前按 [脱离电脑运行](MISSION.md#只读调试和开机运行) 配置 systemd，只运行一份视觉程序。配置完成后不需要电脑。

仅测试视野内红盒的独立 Demo 时，改用 [raspberry-pi-vision 的 V1 部署包和说明](https://github.com/jamescsq47/Robotarm_class_project/blob/raspberry-pi-vision/DEMO.md)，启动命令不带 `--mission`。

## 配套分支

[小车 misson-car](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-car/misson.md) · [魔杖 misson-wand](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-wand/misson.md) · [树莓派 misson-pi](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-pi/misson.md)

[完整接线、协议、状态和故障排查](MISSION.md)。三板联动仍需实车验证。
