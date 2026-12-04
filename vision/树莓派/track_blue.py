"""用树莓派的 USB 摄像头定位蓝色耳机盒，按 Ctrl+C 退出。"""

import subprocess
import json
import sys
import time


WIDTH, HEIGHT = 640, 480
STEP = 8


def blue_region(frame):
    """返回最大蓝色区域的水平重心和包围框。"""
    points = set()
    for y in range(0, HEIGHT, STEP):
        for x in range(0, WIDTH, STEP):
            index = 2 * (y * WIDTH + x)
            # YUYV 每两个像素共享 U 和 V。x 是偶数，取第一个像素。
            light, u, _, v = frame[index:index + 4]
            if light > 20 and u > 141 and u - v > 18:
                points.add((x, y))

    largest = 0
    region = None
    while points:
        stack = [points.pop()]
        left, top = stack[0]
        right, bottom = left, top
        count = total_x = 0
        while stack:
            x, y = stack.pop()
            count += 1
            total_x += x
            left, right = min(left, x), max(right, x)
            top, bottom = min(top, y), max(bottom, y)
            for neighbor in ((x - STEP, y), (x + STEP, y),
                             (x, y - STEP), (x, y + STEP)):
                if neighbor in points:
                    points.remove(neighbor)
                    stack.append(neighbor)
        if count >= 20 and count > largest:
            largest = count
            region = (total_x / count, (left, top, right + STEP - 1, bottom + STEP - 1))
    return region


def direction(center):
    if center is None:
        return "未发现蓝色目标"
    offset = (center - WIDTH / 2) / (WIDTH / 2)
    side = "居中" if abs(offset) <= 0.10 else ("左" if offset < 0 else "右")
    return f"{side}  水平偏差 {offset:+.2f}"


def main():
    preview = sys.argv[1:] == ["--preview"]
    command = [
        "v4l2-ctl", "-d", "/dev/video0",
        f"--set-fmt-video=width={WIDTH},height={HEIGHT},pixelformat=YUYV",
        "--set-parm=5", "--stream-mmap", "--stream-to=-", "--silent",
    ]
    size = WIDTH * HEIGHT * 2
    with subprocess.Popen(command, stdout=subprocess.PIPE) as camera:
        next_report = 0
        try:
            while True:
                frame = camera.stdout.read(size)
                if len(frame) != size:
                    sys.exit("摄像头没有返回完整画面，请检查 USB 连接。")
                now = time.monotonic()
                if now >= next_report:
                    region = blue_region(frame)
                    if preview:
                        stream = sys.stdout.buffer
                        stream.write(json.dumps(region).encode() + b"\n")
                        stream.write(frame)
                        stream.flush()
                    else:
                        print(direction(region[0] if region else None), flush=True)
                    next_report = now + (0.10 if preview else 0.25)
        except KeyboardInterrupt:
            pass
        finally:
            camera.terminate()


if __name__ == "__main__":
    main()
