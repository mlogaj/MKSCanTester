"""Generates the application icon: icon.png (256x256, window icon) and icon.ico (Windows
executable). Run once and commit the results; the build does not run this script.

    python make_icon.py        # requires Pillow

The design is original: a stylized stepper motor seen from the front (gear-shaped
stator, rotor, shaft with a flat) on a rounded square, above two CAN bus lines.
"""

import math
from pathlib import Path

from PIL import Image, ImageDraw

S = 1024  # drawing size; downsampled for anti-aliasing
HERE = Path(__file__).parent

BG = (24, 52, 92, 255)
BG_EDGE = (40, 90, 150, 255)
STEEL = (214, 222, 232, 255)
DARK = (34, 40, 52, 255)
ACCENT = (240, 140, 30, 255)
CAN_L = (120, 190, 255, 255)


def gear_polygon(cx, cy, r_out, r_in, teeth):
    pts = []
    steps = teeth * 4
    for i in range(steps):
        a = 2 * math.pi * i / steps - math.pi / 2
        r = r_out if (i % 4) in (0, 1) else r_in
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def draw() -> Image.Image:
    img = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    m = 24
    d.rounded_rectangle([m, m, S - m, S - m], radius=200, fill=BG, outline=BG_EDGE, width=24)

    # CAN_H / CAN_L
    y = 860
    d.line([(150, y - 30), (874, y - 30)], fill=ACCENT, width=28)
    d.line([(150, y + 30), (874, y + 30)], fill=CAN_L, width=28)

    cx, cy = S // 2, 440
    d.polygon(gear_polygon(cx, cy, 340, 280, 12), fill=STEEL)
    d.ellipse([cx - 230, cy - 230, cx + 230, cy + 230], fill=DARK)
    d.ellipse([cx - 170, cy - 170, cx + 170, cy + 170], fill=ACCENT)
    d.ellipse([cx - 120, cy - 120, cx + 120, cy + 120], fill=DARK)
    # shaft with a flat (D-cut)
    d.ellipse([cx - 80, cy - 80, cx + 80, cy + 80], fill=STEEL)
    d.rectangle([cx - 80, cy - 80, cx + 80, cy - 50], fill=DARK)
    # mounting holes
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        hx, hy = cx + 255 * math.cos(a), cy + 255 * math.sin(a)
        d.ellipse([hx - 18, hy - 18, hx + 18, hy + 18], fill=DARK)
    return img


def main() -> None:
    icon = draw().resize((256, 256), Image.LANCZOS)
    icon.save(HERE / "icon.png", optimize=True)
    icon.save(
        HERE / "icon.ico",
        sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)],
    )


if __name__ == "__main__":
    main()
