#!/usr/bin/env python3
"""
make_markers — 인쇄용 ArUco 마커 PDF (A4 한 장에 하나)

  ros2 run parking_guard make_markers --ids 10 11 12 13 --size_cm 16 --out markers.pdf
  - 100% 크기(실제 크기)로 인쇄. '페이지에 맞춤' 끄기
  - 인쇄 후 검은 네모 한 변을 자로 재서 site.yaml 의 marker_size 와 같은지 확인 (다르면 잰 값으로)
  - 마커 둘레 흰 여백을 자르지 말 것 (여백이 있어야 인식됨)
  - 코팅하면 형광등 반사로 안 보일 수 있음 → 무광 코팅 또는 그냥 종이 + 테이프
"""
import argparse

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..markers import DICT_NAME, render_marker_png

DPI = 300
A4 = (2480, 3508)          # 300dpi


def page(mid, size_cm):
    side = int(round(size_cm / 2.54 * DPI))
    img = Image.new("L", A4, 255)
    m = Image.fromarray(render_marker_png(mid, side))
    x0, y0 = (A4[0] - side) // 2, int(0.12 * A4[1])
    img.paste(m, (x0, y0))
    d = ImageDraw.Draw(img)
    try:
        f = ImageFont.truetype("DejaVuSans-Bold.ttf", 90); fs = ImageFont.truetype("DejaVuSans.ttf", 50)
    except OSError:
        f = fs = ImageFont.load_default()
    ty = y0 + side + 120
    d.text((A4[0] // 2, ty), f"ID {mid}", fill=0, font=f, anchor="mt")
    d.text((A4[0] // 2, ty + 140), f"{DICT_NAME}  /  side {size_cm:.1f} cm (black square)", fill=0, font=fs, anchor="mt")
    d.text((A4[0] // 2, ty + 220), "Print at 100% (no fit-to-page). Do not cut the white border.", fill=90, font=fs, anchor="mt")
    # 자로 확인할 10cm 눈금
    bx = (A4[0] - int(10 / 2.54 * DPI)) // 2; by = A4[1] - 260
    d.line([(bx, by), (bx + int(10 / 2.54 * DPI), by)], fill=0, width=6)
    d.text((A4[0] // 2, by + 30), "10 cm", fill=0, font=fs, anchor="mt")
    return img


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--ids", type=int, nargs="+", default=[10, 11, 12, 13])
    ap.add_argument("--size_cm", type=float, default=16.0)
    ap.add_argument("--out", default="markers.pdf")
    a, _ = ap.parse_known_args(argv)
    pages = [page(i, a.size_cm).convert("RGB") for i in a.ids]
    pages[0].save(a.out, save_all=True, append_images=pages[1:], resolution=DPI)
    print(f"저장: {a.out}  (마커 {a.ids}, 한 변 {a.size_cm}cm) — 100% 크기로 인쇄")


if __name__ == "__main__":
    main()
