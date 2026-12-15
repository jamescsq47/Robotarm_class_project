# 小车端 · STM32F407ZGT6

本分支根目录就是整车固件工程。它接收魔杖的两次测量，控制避障、红盒对准、抓取和返航。控制逻辑在 `App/Src/mission.c`。

## 编译和烧录

准备 ARM GCC、CMake、Ninja 和 STM32CubeProgrammer。将编译工具加入 PATH，在电脑上执行以下命令。已有本分支工作目录时从编译步骤开始。

```sh
git clone --single-branch -b misson-car https://github.com/jamescsq47/Robotarm_class_project.git mission_car
cd mission_car
cmake --preset Release
cmake --build build/Release -j 8
```

断开车轮和机械臂动力，用 ST-LINK 通过 SWD 写入并校验 `build/Release/car_and_arm.hex`。只给 F407 烧这个文件。默认 BMM150 水平放置，+Y 朝车头，+X 朝右。固件已处理 90° 安装偏角，额外修正量保持 0，不需要旋转小车标定。

## 首次联调

1. 按 [接线表](MISSION.md#接线) 连接模块。Zigbee 用 PC12/PD2，9600。树莓派用 PD5/PD6，115200。可选电脑 USB-TTL 用 PB10/PB11，115200、8N1、文本加 CRLF。
2. 让同学启动树莓派的 `--mission` 程序。先保持动力断开，发 `ping`、`mission heading`、`pi last`，分别确认 PONG、`model=y_forward x_offset_cdeg=9000` 和递增的 P1 帧。用 `pi on` 可监看数据，`pi off` 可关闭。
3. 实车运行前清空运动区域，确认上电姿态和接线。恢复动力后，魔杖键 1 测车心正前 150 mm 的地面，键 2 测红盒底部中心。收到第二点后小车会自行出发。正常任务不用发 `vision start` 或 `avoid start`。
4. 用 `mission points` 看测点，`mission status` 看阶段，`!` 急停。对接目标是雷达距盒前表面 117 mm。只有相机确认抬起后才返航。到家后托住盒子，按住魔杖键 3 两秒再松开。

本分支也保留了独立红盒演示入口。测试该模式时只运行 [V1 视觉端](https://github.com/jamescsq47/Robotarm_class_project/blob/raspberry-pi-vision/DEMO.md)，先发 `vision watch`，再发 `vision stop`。确认场地和机械臂可安全运动后，发 `vision start` 执行抓取。

## 配套分支

[小车 misson-car](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-car/misson.md) · [魔杖 misson-wand](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-wand/misson.md) · [树莓派 misson-pi](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-pi/misson.md)

[完整接线、协议、状态和故障排查](MISSION.md)。三板联动仍需实车验证。
