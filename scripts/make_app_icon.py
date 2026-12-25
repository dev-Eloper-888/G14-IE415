"""Draws the app icon (teal pulse on dark tile) as a multi-size .ico."""
import sys
from pathlib import Path

from PIL import Image, ImageDraw

out = Path(sys.argv[1] if len(sys.argv) > 1 else "assets/vislam.ico")
out.parent.mkdir(parents=True, exist_ok=True)
S = 256
img = Image.new("RGBA", (S, S), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
d.rounded_rectangle([8, 8, S - 8, S - 8], radius=48, fill=(24, 24, 27, 255), outline=(45, 212, 191, 255), width=8)
pts = [(40, 136), (88, 136), (112, 72), (148, 192), (172, 120), (216, 120)]
d.line(pts, fill=(45, 212, 191, 255), width=18, joint="curve")
img.save(out, sizes=[(16, 16), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
print(f"icon: {out}")
