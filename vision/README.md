# 树莓派视觉模块

**三板联动入口见 [MISSION.md](../MISSION.md)**。复制 [mission-pi.zip](mission-pi.zip)，解压后运行 `python track_red_box.py --mission --uart /dev/serial0`。不要与旧版转发程序同时运行。

车载树莓派用 USB 摄像头定位竖放的红色 Raspberry Pi 4 包装盒，逐帧输出左右偏差和跟踪状态。2026-12-01 已在 Raspberry Pi 4B 上完成静止和手推试验。与 STM32 联调时，请拷贝 [U 盘部署包](red-box-pi.zip) 并阅读 [串口与自动抓取说明](../DEMO.md)。新增串口功能尚需两端实车联调。下方未加 `--uart` 的命令仅做视觉测试。

![红盒识别结果，绿色四边形标出盒面](results/red-box-detection.jpg)

图为 2026-12-01 的实验室实拍帧，经当前红盒检测程序离线重跑后绘制。绿色四边形是程序计算出的盒面四角。

## 在树莓派上运行

实测设备为 Raspberry Pi 4B，运行 64 位 Raspberry Pi OS 和 Python 3.13。摄像头为 AK-Camera，在 `/dev/video0` 提供 640×480 MJPEG，默认采集 30 FPS。请让红盒的白字和线稿朝向镜头，起点四边完整入画。

在树莓派上克隆仓库后，从仓库根目录执行下面的命令。

```bash
cd vision
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python 树莓派/track_red_box.py
```

进入手推试验前，保持小车静止，等终端连续输出 `locked`。按 Ctrl+C 结束。用下面的命令保存最后一帧的标记图。

```bash
.venv/bin/python 树莓派/track_red_box.py --frames 60 --jpeg red-box-check.jpg
```

两张红盒参考图与脚本放在同一目录。程序在首次定位和重新搜索时匹配盒面纹理，锁定后用光流更新四角。换成带纹理的新目标时，需换参考图并更新对应的参考四角。对于纯色目标，可以先试下面的颜色定位脚本。

现有启动盘上已运行验证的是 `requirements.txt` 所列版本。新建虚拟环境的安装步骤和摄像头权限需在新设备上验证。

## 输出字段

| 字段 | 含义 |
| --- | --- |
| `sequence` | 摄像头帧序号，处理程序跳过旧帧时可能不连续 |
| `state` | `locked` 表示四角入画，`partial` 表示部分出画但仍有坐标，`missing` 时坐标与偏差为 `null` |
| `offset_x` | 归一化水平偏差，左负、居中为零、右正 |
| `center_px`、`corners_px` | 当前安装方向下的像素坐标。输出顺时针旋转 90°，重装相机后须复核左右方向 |
| `captured_monotonic_ms`、`frame_ms` | 树莓派单调时钟上的采集时间戳，以及采集到定位完成的耗时 |

当前程序将 JSON 行写到标准输出。联调时应先在台架上确认 STM32 收到的序号、状态和偏差，再测低速转向、失锁或数据超时停车，以及恢复后的行为。

## 树莓派手推实测

| 试验 | 结果 |
| --- | --- |
| 静止复测 | 150 帧全部锁定，约 30 Hz，单帧延迟 P50 约 45 ms、P95 约 50 ms |
| 第一轮推近 | 首次锁定起至日志第 31 秒前，368 帧中 365 帧完整锁定，约 28.7 Hz，P50 约 44 ms、P95 约 49 ms。[逐帧日志](results/red-box-cart-approach.jsonl) |
| 补充起点参考图后冷启动 | 三次均锁定。进程启动至首次锁定约 1.3–1.9 s，含程序加载、相机预热和首次搜索 |
| 第二轮推近并调整方向 | 日志第 18 秒起至第 30 秒前，347 帧中 320 帧完整锁定、20 帧部分出画、7 帧无位置，约 28.9 Hz，P50 约 43 ms、P95 约 48 ms。[逐帧日志](results/red-box-cart-approach-v2.jsonl) |

第二轮有一次转向将红盒带到画面边缘，约 0.54 s 没有新坐标，完整锁定输出间隔约 1.19 s，包含上述 0.54 s。日志以首条记录的采集时间戳为时间零点。更新率按分段内全部 JSON 行计算，单帧延迟统计取光流帧，量到树莓派定位完成。

## 其他视觉代码

- [红色定位](树莓派/track_red.py)和[蓝色定位](树莓派/track_blue.py)按画面中最大连通颜色区域求偏差，依赖树莓派上的 `v4l2-ctl`（`v4l-utils` 包）。同色背景可能被选中。
- [Windows 蓝色定位预览](电脑端/camera_preview.py)需要 OpenSSH、Tkinter、OpenCV、NumPy 和 Pillow。树莓派端应通过 SSH 提供 `~/vision/track_blue.py`。在 Windows 运行 `python 电脑端/camera_preview.py --host user@raspberrypi.local`，把示例连接目标换成自己的树莓派账号和地址。
- [树莓派 OWL-ViT](树莓派/owlvit/detect_controller_pi.py)、[ORB/SIFT 对照](树莓派/owlvit/match_controller_pi.py)、[树莓派 YOLO-World](树莓派/yoloworld/detect_controller_yolo_pi.py)和[Windows OWL-ViT](电脑端/detect_controller.py)是手柄单张图像的实验源码。继续复现实验时，在树莓派准备 ONNX Runtime、Pillow 和对应的本地模型或参考素材，在 Windows 准备 PyTorch、Transformers、Pillow 和本地 OWL-ViT 缓存。树莓派 OWL-ViT 读取同目录的 `controller-owlvit-fp32.onnx`，YOLO-World 读取同目录的 `yolo.onnx` 和 `controller-text.npy`，ORB/SIFT 读取同目录的 `controller-in-20261126-132538.jpg` 并使用其原有像素标注。这部分的素材和权重通过团队已有的实验备份获取。
