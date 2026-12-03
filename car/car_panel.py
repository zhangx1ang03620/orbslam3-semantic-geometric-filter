#!/usr/bin/env python3
"""Mac 上的小车录制面板：看画面、按钮录制、录完自动取回。只用标准库。

用法：python3 car_panel.py [--open]    然后浏览器打开 http://127.0.0.1:8765
环境变量同 car_session.sh：CAR_HOST、CAR_LOCAL。只监听本机。
"""
import argparse
import base64
import json
import os
import re
import subprocess
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
HOST = os.environ.get("CAR_HOST", "pi@raspberrypi.local")
LOCAL = Path(os.environ.get("CAR_LOCAL", str(Path.home() / "car_recordings")))
PORT = int(os.environ.get("CAR_PANEL_PORT", "8765"))
NAME = re.compile(r"[A-Za-z0-9_-]{1,40}")
SSH = ["ssh", "-i", os.environ.get("CAR_KEY", str(Path.home() / ".ssh/id_ed25519")), "-o", "BatchMode=yes",
       "-o", "IdentitiesOnly=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
       "-o", "ServerAliveCountMax=3", HOST]
AGENT = ("docker exec -i -u ubuntu TurboPi bash -c 'source /opt/ros/humble/setup.bash; "
         "source /home/ubuntu/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=0; "
         "cd /home/ubuntu/rec && exec python3 -u car_agent.py'")


class Car:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.frame, self.frame_at = None, 0.0
        self.status, self.status_at = {}, 0.0
        self.log = []
        self.busy = None            # 正在取回或删除的说明
        self.last_done = None
        self.auto_fetch = True
        threading.Thread(target=self._keep_alive, daemon=True).start()

    def note(self, text):
        with self.lock:
            self.log = (self.log + [time.strftime("%H:%M:%S ") + text])[-12:]

    def _keep_alive(self):
        while True:
            if self.proc is None or self.proc.poll() is not None:
                self.note(f"连接小车 {HOST} …")
                self.proc = subprocess.Popen(SSH + [AGENT], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                             stderr=subprocess.PIPE, text=True, bufsize=1)
                threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
                threading.Thread(target=self._errors, args=(self.proc,), daemon=True).start()
                time.sleep(8)
            else:
                self.send({"cmd": "ping"})
                time.sleep(3)

    def _errors(self, proc):
        for line in proc.stderr:
            if line.strip():
                self.note("小车: " + line.strip()[:160])

    def _read(self, proc):
        for line in proc.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                self.note("小车: " + line.strip()[:160])
                continue
            kind = m.get("type")
            if kind == "frame":
                self.frame, self.frame_at = base64.b64decode(m["jpg"]), time.time()
            elif kind == "status":
                self.status, self.status_at = m, time.time()
            elif kind == "error":
                self.note("错误：" + m.get("message", ""))
            elif kind == "done":
                meta, name = m.get("meta", {}), m.get("name")
                self.last_done = {"name": name, **meta}
                self.note(f"{name} 录完：{meta.get('frames')} 帧，{meta.get('fps')} 帧/秒"
                          + (f"，问题：{meta['error']}" if meta.get("error") else ""))
                if self.auto_fetch and meta.get("frames"):
                    self.run_session("fetch", name)
        self.note("与小车的连接断开，稍后重连")

    def send(self, message):
        try:
            self.proc.stdin.write(json.dumps(message) + "\n")
            self.proc.stdin.flush()
            return True
        except (AttributeError, OSError, ValueError):
            return False

    def run_session(self, action, name):
        with self.lock:
            if self.busy:
                return False
            self.busy = {"fetch": "正在取回 ", "remove": "正在删除小车上的 "}[action] + name

        def work():
            r = subprocess.run([str(HERE / "car_session.sh"), action, name], capture_output=True, text=True)
            tail = (r.stdout + r.stderr).strip().splitlines()
            self.note((tail[-1] if tail else action) if r.returncode == 0
                      else f"{action} {name} 失败：{tail[-1] if tail else r.returncode}")
            self.busy = None
        threading.Thread(target=work, daemon=True).start()
        return True

    def state(self):
        now = time.time()
        local = sorted(p.parent.name for p in LOCAL.glob("*/.verified"))
        return {"connected": now - self.status_at < 4, "car": self.status, "busy": self.busy,
                "frame_age": round(now - self.frame_at, 1) if self.frame else None,
                "local": local, "last_done": self.last_done, "log": self.log, "auto_fetch": self.auto_fetch}


PAGE = r"""<!doctype html><html lang="zh"><meta charset="utf-8"><title>小车录制面板</title>
<style>
body{font:15px/1.5 -apple-system,sans-serif;margin:0;padding:16px;background:#111;color:#eee}
.wrap{display:flex;gap:16px;flex-wrap:wrap;max-width:1100px}
.view{position:relative;flex:1 1 480px;max-width:720px}
.view img{width:100%;background:#000;border-radius:8px;display:block;min-height:240px}
#big{position:absolute;left:0;right:0;top:12px;text-align:center;font-size:34px;font-weight:700;text-shadow:0 0 8px #000}
.side{flex:1 1 300px;max-width:360px}
select,input{font:inherit;background:#222;color:#eee;border:1px solid #555;border-radius:6px;padding:5px}
input[type=number]{width:70px}
button{font:inherit;border:0;border-radius:8px;padding:8px 14px;background:#333;color:#eee;cursor:pointer}
button:disabled{opacity:.4;cursor:default}
#rec{background:#c62828;font-size:20px;font-weight:700;width:100%;padding:14px;margin:10px 0}
pre{background:#1b1b1b;padding:8px;border-radius:8px;white-space:pre-wrap;font-size:12px;min-height:120px}
li{display:flex;justify-content:space-between;gap:8px;margin:3px 0}ul{padding:0;list-style:none}
.warn{color:#ffb74d}.ok{color:#81c784}
</style>
<div class="wrap">
<div class="view"><img id="img" alt="小车画面"><div id="big"></div><div id="hint"></div></div>
<div class="side">
<div id="conn">连接中…</div>
<p>场景 <select id="scene">
<option value="test" data-s="3">试拍 test</option><option value="calib" data-s="60">标定 calib</option>
<option value="S1" data-s="130">S1 静态</option><option value="S2" data-s="130">S2 走动</option>
<option value="S3" data-s="130">S3 静止椅子</option><option value="S4" data-s="130">S4 先静后动</option></select></p>
<p>名字 <input id="name" size="14"> 秒数 <input id="secs" type="number" min="1" max="180"></p>
<p>倒数 <input id="delay" type="number" value="5" min="0" max="30"> 秒
<label><input id="auto" type="checkbox" checked> 录完自动取回</label></p>
<button id="rec">● 开始录制</button> <button id="stop">停止</button>
<h4>小车上的录制</h4><ul id="list"></ul>
<pre id="log"></pre>
</div></div>
<script>
const $=id=>document.getElementById(id);let S=null,touched=false;
const post=(path,body)=>fetch(path,{method:'POST',headers:{'X-Car-Panel':'1','Content-Type':'application/json'},body:JSON.stringify(body||{})}).then(r=>r.json()).then(j=>{if(j.error)alert(j.error)});
function suggest(){const sc=$('scene').value,used=new Set([...(S?.car?.recordings||[]),...(S?.local||[])]);
 let n=sc;if(sc!=='calib'&&sc!=='test'){let i=1;while(used.has(sc+'_run'+i))i++;n=sc+'_run'+i}
 else{let i=2;while(used.has(n)){n=sc+i;i++}}
 $('name').value=n;$('secs').value=$('scene').selectedOptions[0].dataset.s}
$('scene').onchange=()=>{touched=false;suggest()};$('name').oninput=()=>touched=true;
$('rec').onclick=()=>post('/record',{name:$('name').value,seconds:+$('secs').value,delay:+$('delay').value}).then(()=>touched=false);
$('stop').onclick=()=>post('/stop');$('auto').onchange=()=>post('/auto',{on:$('auto').checked});
function phase(t,total,sc){if(!/^S[1-4]_/.test(sc))return '';
 return (t<3?'先静止 3 秒':'第一圈 → 回标记停 3 秒'+(sc.startsWith('S4')?'（停完开始移动椅子）':'')+' → 第二圈 → 回标记停 5 秒 → 按“停止”')}
async function poll(){try{S=await(await fetch('/state')).json();const c=S.car||{};
 $('conn').innerHTML=S.connected?`<span class="ok">已连接</span>　相机 <b class="${c.fps<8?'warn':'ok'}">${c.fps}</b> 帧/秒　小车剩余 ${(c.free_mb/1024).toFixed(1)} GB`:'<span class="warn">未连接小车</span>';
 let big='',hint='';
 if(S.connected&&c.state==='countdown')big=Math.ceil(c.countdown)+' …';
 if(S.connected&&c.state==='recording'){big=`● 录制中 ${c.elapsed.toFixed(0)} / ${c.seconds.toFixed(0)} 秒（${c.frames} 帧）`;hint=phase(c.elapsed,c.seconds,c.name)}
 if(S.connected&&c.state==='saving')big=`写盘中，还剩 ${c.pending} 帧 …`;
 if(S.busy)big=S.busy+' …';
 if(S.frame_age>3)hint='画面已 '+S.frame_age+' 秒没有更新';
 $('big').textContent=big;$('hint').textContent=hint;
 $('rec').disabled=!S.connected||c.state!=='idle'||!!S.busy;$('stop').disabled=!S.connected||(c.state!=='countdown'&&c.state!=='recording');
 const L=$('list');L.innerHTML='';for(const n of c.recordings||[]){const li=document.createElement('li'),have=S.local.includes(n);
  const t=document.createElement('span');t.textContent=n+(have?' ✓已取回':'');li.appendChild(t);
  const b=document.createElement('button');b.textContent=have?'删除车上副本':'取回';b.disabled=!!S.busy||c.state!=='idle';
  b.onclick=()=>{if(!have)post('/fetch',{name:n});else if(confirm('删除小车上的 '+n+'？本机副本保留。'))post('/remove',{name:n})};li.appendChild(b);L.appendChild(li)}
 $('log').textContent=S.log.join('\n');if(!touched&&c.state==='idle')suggest();
}catch(e){$('conn').textContent='面板服务没有响应'}setTimeout(poll,500)}
function pic(){const i=new Image();i.onload=()=>{$('img').src=i.src;setTimeout(pic,300)};i.onerror=()=>setTimeout(pic,1000);i.src='/frame.jpg?'+Date.now()}
suggest();poll();pic();
</script></html>"""


def handler(car):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, kind="application/json"):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False)
            if isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", kind + ("; charset=utf-8" if kind != "image/jpeg" else ""))
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _local(self):
            return self.headers.get("Host", "").split(":")[0] in ("127.0.0.1", "localhost")

        def do_GET(self):
            if not self._local():
                return self._send(403, {"error": "forbidden"})
            path = self.path.split("?")[0]
            if path == "/":
                return self._send(200, PAGE, "text/html")
            if path == "/state":
                return self._send(200, car.state())
            if path == "/frame.jpg" and car.frame:
                return self._send(200, car.frame, "image/jpeg")
            return self._send(404, {"error": "not found"})

        def do_POST(self):
            # 自定义请求头挡掉其他网页的跨站请求
            if not self._local() or self.headers.get("X-Car-Panel") != "1":
                return self._send(403, {"error": "forbidden"})
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            except ValueError:
                return self._send(400, {"error": "请求格式错误"})
            if self.path == "/auto":
                car.auto_fetch = bool(body.get("on"))
                return self._send(200, {})
            if self.path == "/stop":
                return self._send(200, {} if car.send({"cmd": "stop"}) else {"error": "没有连接小车"})
            name = str(body.get("name", ""))
            if not NAME.fullmatch(name):
                return self._send(200, {"error": "名字只能用字母、数字、下划线、短横线"})
            if self.path == "/record":
                if car.busy:
                    return self._send(200, {"error": car.busy + "，等它完成再录"})
                if (LOCAL / name).exists():
                    return self._send(200, {"error": f"本机已有 {name}，换一个名字"})
                ok = car.send({"cmd": "record", "name": name, "seconds": body.get("seconds", 50),
                               "delay": body.get("delay", 5)})
                return self._send(200, {} if ok else {"error": "没有连接小车"})
            if self.path in ("/fetch", "/remove"):
                ok = car.run_session(self.path[1:], name)
                return self._send(200, {} if ok else {"error": "还有任务在进行"})
            return self._send(404, {"error": "not found"})
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--open", action="store_true", help="启动后打开浏览器")
    args = ap.parse_args()
    url = f"http://127.0.0.1:{PORT}"
    try:
        server = ThreadingHTTPServer(("127.0.0.1", PORT), None)
    except OSError:
        print(f"端口 {PORT} 已被占用，面板可能已经在运行：{url}")
        if args.open:
            webbrowser.open(url)
        return
    server.RequestHandlerClass = handler(Car())
    print(f"录制面板：{url}（关掉这个窗口即退出）", flush=True)
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
