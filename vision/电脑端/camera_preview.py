"""在 Windows 上显示树莓派发来的画面和同帧识别结果。"""
import argparse
import json
import queue
import subprocess
import sys
import threading
import tkinter as tk
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageTk
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "树莓派"))
from track_blue import WIDTH, HEIGHT, direction


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="SSH target, for example user@raspberrypi.local")
    args = parser.parse_args()

    root = tk.Tk()
    root.title("树莓派摄像头 · 正在连接")
    canvas = tk.Canvas(root, width=WIDTH, height=HEIGHT, highlightthickness=0)
    canvas.pack()
    status = tk.Label(root, text="正在连接树莓派…", font=("Microsoft YaHei UI", 14))
    status.pack(pady=6)
    ssh = subprocess.Popen(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
         "--", args.host, "python3 ~/vision/track_blue.py --preview"],
        stdout=subprocess.PIPE, creationflags=subprocess.CREATE_NO_WINDOW,
    )
    frames = queue.Queue(maxsize=1)

    def read_frames():
        try:
            while header := ssh.stdout.readline():
                region = json.loads(header)
                data = ssh.stdout.read(WIDTH * HEIGHT * 2)
                if len(data) != WIDTH * HEIGHT * 2:
                    break
                frames.put((data, region))
        finally:
            frames.put((None, None))

    threading.Thread(target=read_frames, daemon=True).start()
    number = 0

    def refresh():
        nonlocal number
        try:
            data, region = frames.get_nowait()
        except queue.Empty:
            root.after(20, refresh)
            return
        if data is None:
            status.config(text="视频连接已结束")
            root.title("树莓派摄像头 · 已断开")
            return
        yuyv = np.frombuffer(data, np.uint8).reshape(HEIGHT, WIDTH, 2)
        rgb = cv2.cvtColor(yuyv, cv2.COLOR_YUV2RGB_YUY2)
        photo = ImageTk.PhotoImage(Image.fromarray(rgb))
        canvas.delete("all")
        canvas.create_image(0, 0, anchor="nw", image=photo)
        canvas.photo = photo
        canvas.create_line(WIDTH // 2, 0, WIDTH // 2, HEIGHT, fill="white", dash=(5, 5))
        if region:
            canvas.create_rectangle(*region[1], outline="#00ff56", width=3)
        status.config(text=direction(region[0] if region else None))
        number += 1
        root.title(f"树莓派摄像头 · 实时画面 {number}")
        root.after(20, refresh)

    root.after(20, refresh)
    try:
        root.mainloop()
    finally:
        ssh.terminate()
        ssh.wait()


if __name__ == "__main__":
    main()
