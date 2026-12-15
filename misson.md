# 魔杖端 · STM32F103C8T6

**进入 `wand-bench`，使用 `mission_f103` 环境。** 仓库根目录的 STM32F407 工程是历史文件，不要烧到魔杖。

## 下载与编译

安装 Git 和 PlatformIO Core。首次构建需联网获取 STM32 编译工具、Arduino 框架和 DFRobot BMM150 库，版本由 `platformio.ini` 指定。

```sh
git clone --single-branch -b misson-wand https://github.com/jamescsq47/Robotarm_class_project.git mission_wand
cd mission_wand/wand-bench
pio run -e mission_f103
```

用 ST-LINK 接好 F103 的 SWD 后执行 `pio run -e mission_f103 -t upload`，或者在 STM32CubeProgrammer 中把 `.pio/build/mission_f103/firmware.bin` 写入 0x08000000 并校验。保留末尾 1 KiB 的魔杖参数区，避免全片擦除。

## 操作

1. 按 [接线表](MISSION.md#接线) 接好魔杖。PB10 接 Zigbee RX、PB11 接 Zigbee TX，9600、8N1。两端无线模块配置成双向透明传输。可在 PA2/PA3 以 115200 调试。
2. 确认车端和相机端已经启动。短按键 1 测车心前方 150 mm 的地面 A，保持稳定约半秒。收到小车 ready 回应后再测 B。
3. 保持出光口位置不变，60 秒内短按键 2 测红盒底部中心附近的地面 B，稳住约半秒。车将自主出发。无需再次指向物体，保持魔杖供电以发送心跳。
4. 行驶和抓取期间按键 3 可取消。到家后托住盒子，避开夹爪，按住键 3 至少两秒松开以卸货。长按键 1 五秒清空测点，准备下一轮。

小车磁力计水平安装，+Y 朝车头、+X 朝车身右侧。魔杖自身沿用原有装配方向。更换魔杖内部传感器方向时，查看 [魔杖独立设置](MISSION.md#魔杖更换安装时的独立设置)。

## 配套分支

[小车 misson-car](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-car/misson.md) · [魔杖 misson-wand](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-wand/misson.md) · [树莓派 misson-pi](https://github.com/jamescsq47/Robotarm_class_project/blob/misson-pi/misson.md)

[完整接线、协议、状态和故障排查](MISSION.md)。三板联动仍需实车验证。
