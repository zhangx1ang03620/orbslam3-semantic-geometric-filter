#!/usr/bin/env python3
"""生成 A4 横向棋盘格 PDF：10×7 格（9×6 内角点），格边长 25 mm。不依赖第三方库。"""
import sys

MM = 72 / 25.4
W, H, SQ = 297 * MM, 210 * MM, 25 * MM
x0, y0 = (W - 10 * SQ) / 2, (H - 7 * SQ) / 2
ops = ["0 g"] + [f"{x0 + i * SQ:.4f} {y0 + j * SQ:.4f} {SQ:.4f} {SQ:.4f} re f"
                 for i in range(10) for j in range(7) if (i + j) % 2 == 0]
ops.append(f"BT /F1 9 Tf {x0:.2f} {y0 - 12:.2f} Td (A4 landscape. Print at 100%. "
           "9x6 inner corners, square = 25 mm. Measure after printing.) Tj ET")
stream = "\n".join(ops).encode()
objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W:.2f} {H:.2f}] /Contents 4 0 R "
        "/Resources << /Font << /F1 5 0 R >> >> >>".encode(),
        b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
pdf, offsets = bytearray(b"%PDF-1.4\n"), []
for i, body in enumerate(objs, 1):
    offsets.append(len(pdf))
    pdf += b"%d 0 obj\n" % i + body + b"\nendobj\n"
xref = len(pdf)
pdf += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
pdf += b"".join(b"%010d 00000 n \n" % o for o in offsets)
pdf += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
open(sys.argv[1], "wb").write(pdf)
