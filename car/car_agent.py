#!/usr/bin/env python3
"""小车端代理：经 SSH 的标准输入输出和 Mac 面板通信。只订阅相机，不发布任何话题。

输入（每行一个 JSON）：{"cmd":"record","name":"S1_run1","seconds":50,"delay":5}
                      {"cmd":"stop"}  {"cmd":"ping"}
输出（每行一个 JSON）：{"type":"frame","jpg":...}  {"type":"status",...}
                      {"type":"done",...}  {"type":"error","message":...}
图像在小车本地按 TUM 格式存盘；传给面板的只是缩小的预览图。
"""
import base64
import json
import queue
import re
import shutil
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2

import record_tum

ROOT = Path(__file__).resolve().parent
PREVIEW_PERIOD = 0.4        # 空闲时预览间隔（秒）
PREVIEW_PERIOD_REC = 1.0    # 录制时降低预览频率，少占资源
CLIENT_TIMEOUT = 20.0       # 这么久没有面板的消息就退出（正在录制则先录完）
MIN_FREE_MB = 500


class Link:
    def __init__(self):
        self.commands = queue.Queue()
        self.last_seen = time.time()
        self.closed = False
        self.dead_output = False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            self.last_seen = time.time()
            try:
                self.commands.put(json.loads(line))
            except ValueError:
                self.send(type="error", message="收到无法解析的命令")
        self.closed = True

    def send(self, **message):
        if self.dead_output:
            return
        try:
            sys.stdout.write(json.dumps(message, ensure_ascii=False) + "\n")
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            self.dead_output = True

    def gone(self):
        return self.closed or self.dead_output or time.time() - self.last_seen > CLIENT_TIMEOUT


class Session:
    """录制状态机：idle -> countdown -> recording -> saving -> idle。"""

    def __init__(self, link, topic):
        self.link, self.topic = link, topic
        self.state, self.name, self.writer = "idle", None, None
        self.start_at = self.end_at = self.seconds = 0.0
        self.arrivals = deque(maxlen=40)
        self.latest = None
        self.encodings = set()
        self.closer = None          # 把内存里排队的帧写完的后台线程
        self.meta = None

    def on_image(self, msg):
        now = time.time()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        img = record_tum.to_bgr(msg.data, msg.height, msg.width, msg.step, msg.encoding)
        self.latest = img
        self.arrivals.append(now)
        if self.state == "recording":
            self.encodings.add(msg.encoding)
            self.writer.put(stamp if stamp > 0 else now, img)

    def fps(self):
        recent = [t for t in self.arrivals if time.time() - t < 5]
        return (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 else 0.0

    def command(self, c):
        kind = c.get("cmd")
        if kind == "record":
            name = str(c.get("name", ""))
            if self.state != "idle":
                return self.link.send(type="error", message="正在录制中")
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", name):
                return self.link.send(type="error", message="名字只能用字母、数字、下划线、短横线")
            if (ROOT / name).exists():
                return self.link.send(type="error", message=f"小车上已有 {name}，换一个名字")
            if shutil.disk_usage(ROOT).free < (MIN_FREE_MB + 300) * 1024 * 1024:
                return self.link.send(type="error", message="小车剩余空间不足，先取回并删除旧录制")
            if time.time() - (self.arrivals[-1] if self.arrivals else 0) > 3:
                return self.link.send(type="error", message="没有收到相机图像")
            self.name = name
            self.seconds = min(max(float(c.get("seconds", 50)), 1), 180)
            self.start_at = time.time() + min(max(float(c.get("delay", 5)), 0), 30)
            self.state = "countdown"
        elif kind == "stop":
            if self.state == "countdown":
                self.state = "idle"
            elif self.state == "recording":
                self.end_at = 0

    def tick(self):
        now = time.time()
        if self.state == "countdown" and now >= self.start_at:
            try:
                self.writer = record_tum.Writer(ROOT / self.name, MIN_FREE_MB)
            except (SystemExit, OSError) as e:
                self.state = "idle"
                return self.link.send(type="error", message=str(e))
            self.encodings = set()
            self.start_at, self.end_at = now, now + self.seconds
            self.state = "recording"
        elif self.state == "recording" and (now >= self.end_at or self.writer.error):
            # 写完排队的帧可能要几十秒，放到后台线程，期间照常给面板发状态
            writer, info = self.writer, {"topic": self.topic, "encoding": sorted(self.encodings)}
            self.state, self.meta = "saving", None
            self.closer = threading.Thread(
                target=lambda: setattr(self, "meta", writer.close(info)))
            self.closer.start()
        elif self.state == "saving" and not self.closer.is_alive():
            meta = self.meta or {"frames": 0, "error": "写盘线程异常退出"}
            self.state, self.writer = "idle", None
            self.link.send(type="done", name=self.name, meta=meta)

    def status(self):
        now = time.time()
        return dict(type="status", state=self.state, name=self.name, fps=round(self.fps(), 1),
                    countdown=round(max(self.start_at - now, 0), 1) if self.state == "countdown" else 0,
                    elapsed=round(now - self.start_at, 1) if self.state == "recording" else 0,
                    seconds=self.seconds,
                    frames=len(self.writer.stamps) if self.writer else 0,
                    pending=self.writer.q.qsize() if self.writer else 0,
                    image_age=round(now - self.arrivals[-1], 1) if self.arrivals else None,
                    free_mb=shutil.disk_usage(ROOT).free // (1024 * 1024),
                    recordings=sorted(p.parent.name for p in ROOT.glob("*/rgb.txt")))


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    link = Link()
    rclpy.init()
    node = rclpy.create_node("car_agent")
    time.sleep(1.5)
    topics = [t for t, k in node.get_topic_names_and_types() if "sensor_msgs/msg/Image" in k]
    raw = [t for t in topics if t.endswith("image_raw")]
    if len(raw) != 1:
        link.send(type="error", message=f"找不到唯一的相机话题：{topics}")
        return
    session = Session(link, raw[0])
    publishers = node.get_publishers_info_by_topic(raw[0])
    reliable = bool(publishers) and all(
        p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
    node.create_subscription(Image, raw[0], session.on_image, QoSProfile(
        depth=50, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT))

    next_preview = next_status = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            while not link.commands.empty():
                session.command(link.commands.get())
            session.tick()
            now = time.time()
            if now >= next_status:
                link.send(**session.status())
                next_status = now + 0.5
            if now >= next_preview and session.latest is not None:
                small = cv2.resize(session.latest, (480, 360))
                ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 55])
                if ok:
                    link.send(type="frame", jpg=base64.b64encode(jpg.tobytes()).decode())
                next_preview = now + (PREVIEW_PERIOD_REC if session.state == "recording" else PREVIEW_PERIOD)
            if link.gone() and session.state not in ("recording", "saving"):
                break
    finally:
        if session.state == "saving":
            session.closer.join()
        elif session.writer:
            session.writer.close({"topic": session.topic, "interrupted": True})
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
