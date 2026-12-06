"""Make the KFUPM logo background transparent (outer white only; the white inside the ring stays).
Usage: python remove_logo_bg.py <logo.png> <out.png>"""
import sys
from collections import deque

import numpy as np
from PIL import Image

src, dst = sys.argv[1:3]
im = Image.open(src).convert("RGB")
a = np.asarray(im).astype(float)
near_white = a.min(axis=2) >= 235
h, w = near_white.shape
bg = np.zeros_like(near_white)                              # outer background = near-white region reachable from the border
todo = deque((y, x) for y in range(h) for x in range(w) if (y in (0, h - 1) or x in (0, w - 1)) and near_white[y, x])
while todo:
    y, x = todo.popleft()
    if bg[y, x]:
        continue
    bg[y, x] = True
    for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
        if 0 <= yy < h and 0 <= xx < w and near_white[yy, xx] and not bg[yy, xx]:
            todo.append((yy, xx))
band = np.zeros_like(bg)                                    # ring pixels within 3 px of the background: anti-aliased edge
for dy in range(-3, 4):
    for dx in range(-3, 4):
        band |= np.roll(np.roll(bg, dy, 0), dx, 1)
band &= ~bg
ring_r = 82.0                                               # red channel of the ring green; white is 255
alpha = np.where(bg, 0.0, 1.0)
alpha_b = np.clip((255 - a[:, :, 0]) / (255 - ring_r), 0, 1)
alpha = np.where(band, alpha_b, alpha)
rgb = a.copy()
safe = np.maximum(alpha, 1e-3)[:, :, None]
rgb = np.where(band[:, :, None], np.clip((a - 255 * (1 - safe)) / safe, 0, 255), rgb)
out = np.dstack([rgb, alpha * 255]).astype(np.uint8)
img = Image.fromarray(out, "RGBA")
img = img.crop(img.getbbox())
img.save(dst)
print("saved", dst, img.size)
