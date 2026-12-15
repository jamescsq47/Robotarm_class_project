"""Optional read-only viewer. Run on the Pi or bridge a spare USB serial port on a PC."""
import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import sys
import threading
import time

PAGE = r"""<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>红盒抓取 · 视觉监视</title><style>
body{margin:3vw auto;max-width:960px;background:#111821;color:#ecf1fa;font:17px system-ui;padding:0 15px}
main{display:flex;gap:24px;flex-wrap:wrap}canvas{width:min(100%,410px);background:#070c12;align-self:start}
section{flex:1;min-width:270px}h2{font-size:16px;color:#93b8e2;margin:22px 0 6px}
pre{white-space:pre-wrap;overflow-wrap:anywhere;line-height:1.65}b{color:#74ecc9}#alarm{color:#ffb775}
</style><h1>红盒抓取 · 视觉监视</h1><main>
<canvas id="view" width="480" height="640"></canvas><section>
<strong id="alarm">等待画面</strong><h2>任务 / 识别</h2><b id="phase"></b><pre id="info"></pre>
<h2>树莓派 → STM32</h2><pre id="tx"></pre><h2>STM32 → 树莓派</h2><pre id="rx"></pre>
<h2>抓取证据</h2><pre id="proof"></pre>
</section></main><script>
const el=id=>document.getElementById(id), ctx=el('view').getContext('2d');
let last=0;
setInterval(()=>{el('alarm').textContent=Date.now()-last>2000?'画面未更新 · 请检查连接':'实时预览'},350);
async function update(){
 try {
  const r=await fetch('/frame',{cache:'no-store',signal:AbortSignal.timeout(2000)});
  if(r.status===200){
   const {record:d,jpeg,age}=await r.json();
   let img=new Image();img.src='data:image/jpeg;base64,'+jpeg;await img.decode();
   ctx.save();ctx.translate(480,0);ctx.rotate(Math.PI/2);ctx.drawImage(img,0,0);ctx.restore();
   ctx.fillStyle='#ffffff99';ctx.fillRect(239,0,2,640);
   if(d.corners_px){
    ctx.strokeStyle=d.state==='locked'?'#18ff84':'#ffbb52';ctx.lineWidth=3;ctx.beginPath();
    for(const [x,y] of d.corners_px)ctx.lineTo(x,y);
    ctx.closePath();ctx.stroke();
   }
   el('phase').textContent=(d.phase||'—')+' / '+({locked:'完整识别',partial:'部分可见',missing:'未识别'}[d.state]||d.state);
   el('info').textContent='任务 '+(d.task??'—')+'   帧 '+d.sequence+'   模式 '+d.mode+
     '\n水平偏差 '+(d.offset_x??'—')+'   处理 '+d.vision_ms+' ms';
   el('tx').textContent=d.uart_tx||'未启用任务串口';
   el('rx').textContent=(d.uart_rx||'无回包')+(d.ack?'  ✓':'  未确认');
   el('proof').textContent=['无','静止基准','已抬起'][d.proof]||'—';
   last=Date.now()-Math.round(age*1000);
  }
 }catch(e){}finally{setTimeout(update,150)}
}
update()</script></html>""".encode("utf-8")


def encode_frame(record, frame):
    return json.dumps(dict(record=record, jpeg=base64.b64encode(frame).decode("ascii")),
                      separators=(",", ":")).encode("ascii")


class Viewer:
    def __init__(self):
        self.latest = None

    def publish(self, record, frame):
        # One atomic reference swap. No encoding, I/O or waiting in the tracking loop.
        self.latest = (time.monotonic(), record, frame)

    def serve(self, port):
        viewer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                if self.path == "/":
                    content, kind = PAGE, "text/html; charset=utf-8"
                elif self.path == "/frame":
                    item = viewer.latest
                    if item is None:
                        self.send_response(204)
                        self.end_headers()
                        return
                    stamp, record, frame = item
                    age = max(0, time.monotonic()-stamp)
                    content = b'{"age":%.3f,' % age + encode_frame(record, frame)[1:]
                    kind = "application/json"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)

        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return server

    def mirror(self, device, baud):
        import serial
        while True:
            try:
                with serial.Serial(device, baud, write_timeout=3, exclusive=True) as port:
                    stamp = None
                    while True:
                        item = self.latest
                        if item is None or stamp == item[0]:
                            time.sleep(.03)
                            continue
                        stamp, record, frame = item
                        port.write(encode_frame(record, frame) + b"\n")
                        port.flush()
                        time.sleep(.08)
            except (serial.SerialException, OSError):
                time.sleep(2)

    def receive(self, port):
        # Buffered reads are much faster than serial.readline() for large JPEGs.
        pending = bytearray()
        while True:
            pending.extend(port.read(max(1, min(port.in_waiting, 65536))))
            while b"\n" in pending:
                line, _, pending = pending.partition(b"\n")
                try:
                    msg = json.loads(line)
                    frame = base64.b64decode(msg["jpeg"], validate=True)
                    if isinstance(msg["record"], dict) and frame.startswith(b"\xff\xd8"):
                        self.publish(msg["record"], frame)
                        r = msg["record"]
                        print(r.get("sequence"), r.get("state"), r.get("uart_tx"), "->", r.get("uart_rx"), flush=True)
                except (ValueError, KeyError, TypeError):
                    continue
            if len(pending) > 1024*1024:
                pending.clear()


def start(args):
    viewer = Viewer()
    if args.preview:
        try:
            viewer.serve(args.preview)
        except OSError as exc:
            print(f"Preview unavailable: {exc}", file=sys.stderr)
    if args.debug_usb:
        threading.Thread(target=viewer.mirror, args=(args.debug_usb, args.debug_baud), daemon=True).start()
    return viewer


if __name__ == "__main__":
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="PC debug receiver, e.g. COM7")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--http", type=int, default=8765)
    args = parser.parse_args()
    viewer = Viewer()
    viewer.serve(args.http)
    print(f"http://127.0.0.1:{args.http}/", flush=True)
    try:
        with serial.Serial(args.port, args.baud, timeout=.2) as port:
            viewer.receive(port)
    except KeyboardInterrupt:
        pass
