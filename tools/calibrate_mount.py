"""Optional offline comparison tool. Normal missions use on-board learning.

The apply subcommand replaces both autonomous settings with a fixed test fit.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import time

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "mission_car/build/mount"
CAR = ROOT / "mission_car/App/Inc/mission_mount.h"
WAND = ROOT / "mission_wand/wand-bench/src/mission_mount.h"


def add(a, b):
    return [x+y for x, y in zip(a, b)]


def scale(a, s):
    return [x*s for x in a]


def sub(a, b):
    return add(a, scale(b, -1))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    if not norm(a) > 1e-6:
        raise ValueError("退化向量，请重新采样")
    return scale(a, 1/norm(a))


def mean(rows):
    return [sum(col)/len(rows) for col in zip(*rows)]


def quarter_turns(rows):
    """m(h) = centre + C cos(h) + S sin(h), clockwise from the floor mark."""
    m = [row[:3] for row in rows]
    c, s = sub(m[0], m[2]), sub(m[1], m[3])
    c, s = scale(c, .5), scale(s, .5)
    radius = (norm(c)+norm(s))*.5
    if not 5 < radius < 100 or abs(norm(c)-norm(s)) > .25*radius:
        raise ValueError("水平场太弱或两轴幅值不一致，请检查磁干扰")
    if abs(dot(unit(c), unit(s))) > .18:
        raise ValueError("四方向不正交，请检查每次是否顺时针转 90 度")
    centre = mean(m)
    if norm(sub(mean([m[0], m[2]]), centre)) > max(1.2, radius*.08):
        raise ValueError("对向读数的中点不一致，请检查站位和磁干扰")
    return centre, c, s, unit(cross(c, s)), radius


def car_fit(rows):
    centre, c, s, _, _ = quarter_turns(rows)
    # Left inverse of the 3x2 matrix [C S]. Cancels the constant vertical
    # component and hard iron even when BMM is tilted or turned over.
    cc, cs, ss = dot(c, c), dot(c, s), dot(s, s)
    det = cc*ss-cs*cs
    return [centre, scale(sub(scale(c, ss), scale(s, cs)), 1/det),
            scale(sub(scale(s, cc), scale(c, cs)), 1/det)]


def basis(up, forward):
    if abs(dot(up, forward)) > .14:
        raise ValueError("水平和竖直两组不垂直，请检查杖头俯仰")
    left = unit(cross(up, forward))
    return [cross(left, up), left, up]


def wand_fit(rows):
    top, c, _, mag_up, r = quarter_turns(rows[:4])
    down, _, _, mag_down, r2 = quarter_turns(rows[4:])
    if abs(r-r2) > r*.15:
        raise ValueError("两组水平磁场差异过大")
    acc = []
    for group in (rows[:4], rows[4:]):
        samples = [row[3:] for row in group]
        axis = unit(mean(samples))
        if any(not .9 < norm(a) < 1.1 or dot(unit(a), axis) < .997 for a in samples):
            raise ValueError("姿态变化过大，请保持每组的水平或竖直姿态")
        acc.append(axis)
    # With the beam pointing down, local up is minus the beam axis.
    imu = basis(acc[0], scale(acc[1], -1))
    mag = basis(mag_up, scale(mag_down, -1))
    # The two circle centres are additive bias + vertical field times up.
    diff = sub(mag_up, mag_down)
    vertical = dot(sub(top, down), diff)/dot(diff, diff)
    b1, b2 = sub(top, scale(mag_up, vertical)), sub(down, scale(mag_down, vertical))
    if norm(sub(b1, b2)) > max(2, .10*r):
        raise ValueError("磁场中心不一致，请检查竖直组的转动方向和附近铁件")
    # BMM raw -> wand body -> MPU raw, independent of PCB orientation.
    matrix = [[sum(imu[k][i]*mag[k][j] for k in range(3)) for j in range(3)]
              for i in range(3)]
    ref = unit([dot(c, mag[0]), dot(c, mag[1])])
    return [mean([b1, b2]), *matrix, imu[0], ref]


def parse(device, line):
    if device == "car":
        match = re.search(r"age_ms=(\d+) field_nt=(-?\d+),(-?\d+),(-?\d+)", line)
        if not match or int(match[1]) > 200:
            return None
        return [int(v)/1000 for v in match.groups()[1:]]
    words = line.split()
    if len(words) != 8 or words[0] != "ACC_G" or words[4] != "MAG_UT":
        return None
    try:
        return [float(x) for x in words[5:]+words[1:4]]
    except ValueError:
        return None


def sample(port, device):
    readings = []
    for _ in range(18):
        port.reset_input_buffer()
        port.write(b"mag\r\n" if device == "car" else b"p")
        row = parse(device, port.readline().decode("ascii", "ignore"))
        if row and all(math.isfinite(x) for x in row):
            readings.append(row)
        if len(readings) == 10:
            break
        time.sleep(.14)
    if len(readings) < 10:
        raise ValueError("未收到足够的有效读数，请检查调试串口及传感器")
    avg = mean(readings)
    if any(norm(sub(row[:3], avg[:3])) > 3 or norm(sub(row[3:], avg[3:])) > .05
           for row in readings):
        raise ValueError("读数不稳定，保持静止后重试")
    return avg


def capture(device, name):
    import serial
    rows = []
    with serial.Serial(name, 115200, timeout=.45, write_timeout=.5) as port:
        for i in range(4 if device == "car" else 8):
            pose = "小车车头" if device == "car" else "魔杖水平，杖头"
            if i >= 4:
                pose = "杖头垂直向下，沿杖身的上表面标记"
            direction = ("参考线正向", "参考线右侧", "参考线反向", "参考线左侧")[i%4]
            while True:
                input(f"{i+1}. {pose}朝{direction}，静止后按回车 ")
                try:
                    rows.append(sample(port, device))
                    break
                except ValueError as error:
                    print(error)
            print("已记录", [round(x, 3) for x in rows[-1]])
    (car_fit if device == "car" else wand_fit)(rows)
    DATA.mkdir(parents=True, exist_ok=True)
    path = DATA / (device + ".json")
    path.write_text(json.dumps(rows, indent=2), encoding="utf8")
    print("单板校验通过", path)

def render(tag, params):
    def array(row):
        return "{" + ",".join(f"{x:.10e}f" for x in row) + "}"
    return ("#pragma once\n// Generated by calibrate_mount.py. Both boards must use the same tag.\n"
            f"#define MISSION_MOUNT_TAG {tag}\n"
            "#define MISSION_MOUNT_VALUES {" + ",".join(array(row) for row in params) + "}\n")


def headers(car, wand):
    for rows, n, width in ((car, 4, 3), (wand, 8, 6)):
        if len(rows) != n or any(len(row) != width or not all(math.isfinite(v) for v in row) for row in rows):
            raise ValueError("标定文件格式错误")
    fitted = car_fit(car), wand_fit(wand)
    digest = hashlib.sha256(json.dumps(fitted).encode()).hexdigest()
    tag = int(digest[:12], 16) % 999999999 + 1
    return tag, render(tag, fitted[0]), render(tag, fitted[1])


def apply():
    tag, car, wand = headers(*(json.loads((DATA / f"{d}.json").read_text(encoding="utf8"))
                               for d in ("car", "wand")))
    for path, text in ((CAR, car), (WAND, wand)):
        tmp = path.with_suffix(".tmp")
        tmp.write_text(text, encoding="utf8")
        tmp.replace(path)
    print(f"两端标定号 {tag}。请重新编译并烧录小车和魔杖。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    for board in ("car", "wand"):
        commands.add_parser(board).add_argument("port")
    commands.add_parser("apply")
    args = parser.parse_args()
    try:
        if args.mode == "apply":
            apply()
        else:
            capture(args.mode, args.port)
    except (OSError, ValueError, ImportError) as exc:
        parser.exit(1, f"未完成标定。{exc}\n")
