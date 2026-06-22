#!/usr/bin/env python3
"""Assemble GUI screenshots (from the /gui/screenshot capture loop) into a GIF.

Usage: python3 make_gif.py <frames_dir> <out.gif> [fps]
Crops each frame to the track band, downscales, drops consecutive duplicate
frames (the parked/reset phase), and writes a looping GIF with PIL.
"""
import sys
from pathlib import Path
from PIL import Image

CROP = (0.05, 0.38, 0.95, 0.80)  # l, t, r, b as fractions of the full window
OUT_W = 520


def main():
    frames_dir, out = Path(sys.argv[1]), sys.argv[2]
    fps = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
    paths = sorted(frames_dir.glob("*.png"))
    if not paths:
        sys.exit(f"no frames in {frames_dir}")
    imgs, prev = [], None
    for p in paths:
        im = Image.open(p).convert("RGB")
        w, h = im.size
        im = im.crop((int(CROP[0] * w), int(CROP[1] * h),
                      int(CROP[2] * w), int(CROP[3] * h)))
        im = im.resize((OUT_W, int(OUT_W * im.height / im.width)))
        q = im.quantize(colors=64)
        bytes_ = q.tobytes()
        if bytes_ == prev:  # car parked: identical frame, skip
            continue
        prev = bytes_
        imgs.append(q)
    if not imgs:
        sys.exit("all frames identical")
    imgs[0].save(out, save_all=True, append_images=imgs[1:],
                 duration=int(1000 / fps), loop=0, optimize=True)
    print(f"{out}: {len(imgs)} frames (of {len(paths)}), "
          f"{Path(out).stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
