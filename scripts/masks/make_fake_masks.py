#!/usr/bin/env python3
"""为一个 TUM 序列生成假掩码，用来测试过滤流程。只用标准库。

用法：make_fake_masks.py <序列目录> <输出目录> zero|left
  zero  全 0（什么都不删）
  left  左半边为实例 1
"""
import os
import struct
import sys
import zlib
from pathlib import Path

W, H = 640, 480


def gray_png(rows):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))
    raw = b"".join(b"\x00" + r for r in rows)
    ihdr = struct.pack(">IIBBBBB", len(rows[0]), len(rows), 8, 0, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b"")


if __name__ == "__main__":
    if len(sys.argv) != 4 or sys.argv[3] not in ("zero", "left"):
        raise SystemExit(__doc__)
    seq, out, kind = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    row = bytes(W) if kind == "zero" else b"\x01" * (W // 2) + bytes(W - W // 2)
    out.mkdir(parents=True, exist_ok=True)
    one = out / "_mask.png"
    one.write_bytes(gray_png([row] * H))
    frames = sorted((seq / "rgb").glob("*.png"))
    for f in frames:
        link = out / f.name
        if not link.exists():
            os.link(one, link)          # 硬链接，不占额外空间
    print(f"{kind}: {len(frames)} masks in {out}")
