#!/usr/bin/env python3
"""在小车的 ROS2 容器里运行：把相机话题录成 TUM 格式（rgb/ + rgb.txt），供 mono_tum 直接读取。

用法：
  python3 record_tum.py --list                      # 列出图像话题
  python3 record_tum.py --out ~/rec/S1_run1 --seconds 40
只订阅图像，不发布任何话题，不控制电机。
"""
import argparse
import json
import queue
import shutil
import threading
import time
from pathlib import Path

import cv2
import numpy as np


def to_bgr(data, height, width, step, encoding):
    """把 sensor_msgs/Image 的字节转成 BGR 图。不认识的编码直接报错。"""
    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1, "yuv422_yuy2": 2, "yuyv": 2, "yuy2": 2,
                "yuv422": 2, "uyvy": 2}.get(encoding)
    if channels is None:
        raise ValueError(f"不支持的图像编码：{encoding}")
    buf = np.frombuffer(bytes(data), np.uint8).reshape(height, step)[:, :width * channels]
    img = buf.reshape(height, width, channels) if channels > 1 else buf
    if encoding == "bgr8":
        return img.copy()
    if encoding == "rgb8":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if encoding == "mono8":
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if encoding in ("yuv422", "uyvy"):      # ROS 里 yuv422 指 UYVY
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_UYVY)
    return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)


class Writer:
    """后台线程写盘。队列满时丢帧并计数，不阻塞订阅回调。"""

    def __init__(self, out, min_free_mb):
        self.out = Path(out).expanduser()
        if (self.out / "rgb.txt").exists():
            raise SystemExit(f"{self.out} 里已有录制，换一个目录名")
        (self.out / "rgb").mkdir(parents=True, exist_ok=True)
        self.min_free = min_free_mb * 1024 * 1024
        # SD 卡快满时写盘会慢于相机帧率，先在内存里排队（树莓派 16 GB；2000 帧约 1.8 GB）
        self.q = queue.Queue(maxsize=2000)
        self.stamps = []
        self.dropped = 0
        self.error = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def put(self, stamp, img):
        try:
            self.q.put_nowait((stamp, img))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        index = open(self.out / "rgb.txt", "w")
        index.write("# color images\n# recorded on TurboPi\n# timestamp filename\n")
        while True:
            item = self.q.get()
            if item is None:
                break
            if self.error:
                continue
            stamp, img = item
            if shutil.disk_usage(self.out).free < self.min_free:
                self.error = "剩余空间不足，已停止写入"
                continue
            name = f"rgb/{stamp:.6f}.png"
            if not cv2.imwrite(str(self.out / name), img, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                self.error = f"写图片失败：{name}"
                continue
            index.write(f"{stamp:.6f} {name}\n")
            index.flush()
            self.stamps.append(stamp)
        index.close()

    def close(self, extra):
        self.q.put(None)
        self.thread.join()
        n = len(self.stamps)
        span = self.stamps[-1] - self.stamps[0] if n > 1 else 0.0
        gaps = np.diff(self.stamps) if n > 1 else np.array([0.0])
        meta = dict(extra, frames=n, seconds=round(span, 2),
                    fps=round((n - 1) / span, 2) if span > 0 else 0,
                    max_gap_s=round(float(gaps.max()), 3), dropped=self.dropped, error=self.error)
        (self.out / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False))
        return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true", help="列出图像话题后退出")
    ap.add_argument("--topic", help="图像话题；不填时自动选唯一的 image_raw")
    ap.add_argument("--out", help="输出目录")
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--delay", type=float, default=5, help="开始前倒计时秒数")
    ap.add_argument("--min-free-mb", type=int, default=500)
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node("record_tum")
    time.sleep(1.5)     # 等发现话题
    topics = [t for t, types in node.get_topic_names_and_types() if "sensor_msgs/msg/Image" in types]
    if args.list:
        print("\n".join(topics) or "没有发现图像话题")
        return
    if not args.out:
        raise SystemExit("需要 --out")
    topic = args.topic
    if not topic:
        raw = [t for t in topics if t.endswith("image_raw")]
        if len(raw) != 1:
            raise SystemExit(f"无法自动选择话题，用 --topic 指定。现有：{topics}")
        topic = raw[0]

    for s in range(int(args.delay), 0, -1):
        print(f"{s} 秒后开始", flush=True)
        time.sleep(1)

    writer = Writer(args.out, args.min_free_mb)
    encodings = set()

    def on_image(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0:
            stamp = time.time()
        encodings.add(msg.encoding)
        writer.put(stamp, to_bgr(msg.data, msg.height, msg.width, msg.step, msg.encoding))

    # 图像消息大，发布端支持可靠传输时就用可靠传输，减少丢帧
    publishers = node.get_publishers_info_by_topic(topic)
    reliable = bool(publishers) and all(
        p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE if reliable
                     else ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Image, topic, on_image, qos)
    print(f"开始录制 {topic}，{args.seconds:.0f} 秒", flush=True)
    end = time.time() + args.seconds
    try:
        while time.time() < end and not writer.error:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print("手动停止")
    meta = writer.close({"topic": topic, "encoding": sorted(encodings)})
    node.destroy_node()
    rclpy.try_shutdown()
    print(json.dumps(meta, indent=2, ensure_ascii=False))
    if meta["frames"] == 0 or meta["error"]:
        raise SystemExit("录制失败，见上面的 meta")


if __name__ == "__main__":
    main()
