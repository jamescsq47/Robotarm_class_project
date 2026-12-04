"""用树莓派的 USB 摄像头定位一个红色物品，按 Ctrl+C 退出。"""

import subprocess
import sys


WIDTH, HEIGHT = 640, 480
STEP = 8


def red_center(frame):
    """在稀疏网格上找最大的连通红色区域，返回其水平中心。"""
    points = set()
    for y in range(0, HEIGHT, STEP):
        for x in range(0, WIDTH, STEP):
            index = 2 * (y * WIDTH + x)
            # YUYV 每两个像素共享 U 和 V。x 是偶数，取第一个像素。
            light, u, _, v = frame[index:index + 4]
            if light > 35 and v > 155 and v - u > 35:
                points.add((x, y))

    largest = 0
    center = None
    while points:
        stack = [points.pop()]
        count = total_x = 0
        while stack:
            x, y = stack.pop()
            count += 1
            total_x += x
            for neighbor in ((x - STEP, y), (x + STEP, y),
                             (x, y - STEP), (x, y + STEP)):
                if neighbor in points:
                    points.remove(neighbor)
                    stack.append(neighbor)
        if count >= 20 and count > largest:
            largest = count
            center = total_x / count
    return center


def direction(center):
    if center is None:
        return "未发现红色目标"
    offset = (center - WIDTH / 2) / (WIDTH / 2)
    side = "居中" if abs(offset) <= 0.10 else ("左" if offset < 0 else "右")
    return f"{side}  水平偏差 {offset:+.2f}"


def main():
    command = [
        "v4l2-ctl", "-d", "/dev/video0",
        f"--set-fmt-video=width={WIDTH},height={HEIGHT},pixelformat=YUYV",
        "--set-parm=5", "--stream-mmap", "--stream-to=-", "--silent",
    ]
    size = WIDTH * HEIGHT * 2
    with subprocess.Popen(command, stdout=subprocess.PIPE) as camera:
        try:
            while True:
                frame = camera.stdout.read(size)
                if len(frame) != size:
                    sys.exit("摄像头没有返回完整画面，请检查 USB 连接。")
                print(direction(red_center(frame)), flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            camera.terminate()


if __name__ == "__main__":
    main()
