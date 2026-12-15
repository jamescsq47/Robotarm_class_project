"""USB SSH preview with local Raspberry Pi box tracking."""
import json
import argparse
import subprocess
import sys
import threading
import tkinter as tk
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageTk

assets = Path(__file__).resolve().parents[1] / "树莓派"
sys.path.insert(0, str(assets))
from track_red_box import BoxTracker

capture = """
import cv2,sys
c=cv2.VideoCapture(0,cv2.CAP_V4L2)
c.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
c.set(3,640)
c.set(4,480)
c.set(cv2.CAP_PROP_CONVERT_RGB,0)
try:
 while True:
  ok,f=c.read()
  if not ok: break
  sys.stdout.buffer.write(f.size.to_bytes(4,'big')+f.tobytes())
  sys.stdout.buffer.flush()
finally: c.release()
"""


def main():
    import time
    from red_region import red_region
    pi_red = '--pi-red' in sys.argv
    options = argparse.ArgumentParser(add_help=False)
    options.add_argument('--rotation', type=int, choices=(0, 90, 180, 270))
    options.add_argument('--hfov', type=float)
    options.add_argument('--host', default='pi@10.12.194.1')
    args, _ = options.parse_known_args()
    if args.rotation is not None and not pi_red:
        options.error('--rotation requires --pi-red')
    strict = not pi_red and '--sift' in sys.argv
    rotation = cv2.ROTATE_90_COUNTERCLOCKWISE if '--inverted' in sys.argv else cv2.ROTATE_90_CLOCKWISE
    tracker = BoxTracker(assets/'red_box_reference.jpg', assets/'red_box_reference_start.jpg') if strict else None
    mode = '图案匹配' if strict else '红色定位'
    root = tk.Tk()
    root.title('红盒实时预览 · 连接中')
    panel = tk.Label(root)
    panel.pack()
    info = tk.Label(root, text='正在连接树莓派', font=('Microsoft YaHei UI', 13))
    info.pack(pady=6)
    command = 'PYTHONPATH=$HOME/vision/owlvit/packages python3 -'
    if pi_red:
        mode = '树莓派红色定位'
        command = ('cd ~/goto_pick_pi/vision/树莓派 && '
                   'PYTHONPATH=$PWD/deps:$HOME/vision/owlvit/packages python3 track_red_color.py --preview')
        if args.rotation is not None:
            command += f' --rotation {args.rotation}'
        if args.hfov is not None:
            command += f' --hfov {args.hfov}'
        if '--uart' in sys.argv:
            command += ' --uart /dev/serial0'
            mode += ' · 串口'
    if args.host.startswith('-'):
        options.error('Expected user@host')
    target = [args.host]
    if '--wifi' in sys.argv:
        from ipaddress import IPv4Address
        host = IPv4Address(sys.argv[sys.argv.index('--wifi') + 1])
        target = ['-o','HostKeyAlias=10.12.194.1','-b','192.168.137.1',f'pi@{host}']
    ssh = subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
        '-o','ConnectTimeout=5',*target,
        command],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, creationflags=subprocess.CREATE_NO_WINDOW)
    if not pi_red:
        ssh.stdin.write(capture.encode())
    ssh.stdin.close()
    latest = None

    def receive():
        nonlocal latest
        while True:
            size = int.from_bytes(ssh.stdout.read(4),'big')
            if not 0 < size < 2000000:
                break
            data = ssh.stdout.read(size)
            if len(data) != size:
                break
            latest = data
        latest = b''

    threading.Thread(target=receive,daemon=True).start()
    previous = None
    count = hits = 0
    def show():
        nonlocal previous,count,hits
        data = latest
        if data == b'':
            info.config(text='连接已结束')
            panel.config(image='')
            root.title('红盒实时预览 · 已断开')
            return
        if data is not previous:
            previous = data
            if pi_red:
                header, data = data.split(b'\n', 1)
                record = json.loads(header)
            frame = cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
            if frame is not None:
                count += 1
                state = '寻找目标'
                quad = None
                if pi_red:
                    degrees = record.get('rotation', 270)
                    if degrees:
                        frame = cv2.rotate(frame, {90: cv2.ROTATE_90_CLOCKWISE,
                                                   180: cv2.ROTATE_180,
                                                   270: cv2.ROTATE_90_COUNTERCLOCKWISE}[degrees])
                    if record['corners_px']:
                        quad = np.array(record['corners_px'],np.int32)
                        label = '已锁定' if record['state']=='locked' else '部分入画'
                        state = f"{label} x={record['offset_x']:+.3f}"
                elif strict:
                    _,result = tracker.update(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY),time.monotonic())
                    if result is not None:
                        quad = np.rint(result[0]).astype(np.int32)
                        state = '已锁定' if np.all((quad>=0)&(quad<[640,480])) else '部分入画'
                    elif '--candidate' in sys.argv:
                        box = red_region(frame)
                        if box:
                            x,y,w,h = box
                            cv2.rectangle(frame,(x,y),(x+w-1,y+h-1),(0,215,255),2)
                            state = f'红色候选 {h}×{w} · 未锁定'
                else:
                    box = red_region(frame)
                    if box:
                        x,y,w,h = box
                        quad = np.array([[x,y],[x+w-1,y],[x+w-1,y+h-1],[x,y+h-1]],np.int32)
                        state = f'红色目标 {h} × {w} px'
                if quad is not None:
                    hits += 1
                    cv2.polylines(frame,[quad],True,(40,255,40),2,cv2.LINE_AA)
                rgb = cv2.cvtColor(frame if pi_red else cv2.rotate(frame,rotation),cv2.COLOR_BGR2RGB)
                panel.photo = ImageTk.PhotoImage(Image.fromarray(rgb))
                panel.config(image=panel.photo)
                label = mode
                if pi_red and 'uart_status' in record:
                    label = {'waiting':'等待应答', 'ok':'STM32 已应答',
                             'no_ack':'无有效应答 · 继续发送', 'offline':'串口已停发'}[record['uart_status']]
                if '--wifi' in sys.argv:
                    label = 'Wi-Fi · ' + label
                detail = ''
                if pi_red and record.get('tx'):
                    tx = record['tx']
                    delay = '过期或时间戳异常' if tx['age']==999 else f"{tx['age']} ms"
                    detail = f"\n发送 #{tx['seq']}   lock={tx['lock']}   {delay}   连续确认 {tx['streak']}"
                info.config(text=label+'   ·   '+state+detail)
                age = f" · {record['age_ms']} ms" if pi_red else ''
                root.title(f'红盒实时预览 · {label} · {state} · {hits}/{count}{age}')
        root.after(8,show)
    root.after(10,show)
    try:
        root.mainloop()
    finally:
        ssh.terminate()
        ssh.wait()


if __name__ == '__main__':
    main()
