"""World land mask for the long-haul routes' maps (web/img/world_land.png, read by web/js/ui/longhaul.js).

    python tools/build_worldmap.py

Equirectangular, 2048 x 1024 (lon -180..180 left to right, lat 90..-90 top to bottom), 8-bit grey =
the land fraction of the pixel (2 x 2 supersampled: smooth coasts when the map scales it up).  Land is
elevation above sea level in the AWS Terrain Tiles (terrarium, zoom 4: 256 tiles, ~10 MB, cached in
.cache/worldgen/ like the site terrain).  Beyond the tiles' +-85.05 deg the nearest row is used.
Needs requirements-worldgen.txt (Pillow).
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from worldgen import fetch  # noqa: E402

Z = 4
W, H = 2048, 1024
OUT = ROOT / "web" / "img" / "world_land.png"
TERRARIUM = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"


def main():
    from PIL import Image
    n = 2 ** Z
    jobs = [(TERRARIUM.format(z=Z, x=x, y=y), f"terrarium/{Z}/{x}/{y}.png") for y in range(n) for x in range(n)]
    paths = fetch.fetch_many(jobs, missing_ok=True)
    mos = np.full((n * 256, n * 256), -100.0, dtype=np.float32)       # absent tiles: open ocean
    for _, rel in jobs:
        p = paths[rel]
        if p is None:
            continue
        x, y = (int(v) for v in rel[:-4].split("/")[2:])
        with Image.open(p) as im:
            rgb = np.asarray(im.convert("RGB"), dtype=np.float32)
        mos[y * 256:(y + 1) * 256, x * 256:(x + 1) * 256] = rgb[..., 0] * 256.0 + rgb[..., 1] + rgb[..., 2] / 256.0 - 32768.0
    land = np.zeros((H, W), dtype=np.float32)
    N = n * 256
    for sy in (0.25, 0.75):
        lat = 90.0 - (np.arange(H) + sy) / H * 180.0
        latc = np.radians(np.clip(lat, -85.05, 85.05))
        py = ((1.0 - np.log(np.tan(latc) + 1.0 / np.cos(latc)) / math.pi) / 2.0 * N).astype(int).clip(0, N - 1)
        for sx in (0.25, 0.75):
            lon = -180.0 + (np.arange(W) + sx) / W * 360.0
            px = ((lon + 180.0) / 360.0 * N).astype(int).clip(0, N - 1)
            land += (mos[py[:, None], px[None, :]] > 0.0).astype(np.float32)
    land[lat_rows(H, -85.05)] = np.maximum(land[lat_rows(H, -85.05)], 4.0)     # Antarctica's interior
    img = Image.fromarray((land / 4.0 * 255.0 + 0.5).astype(np.uint8), mode="L")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    img.save(OUT, optimize=True)
    print(f"{OUT}: {OUT.stat().st_size // 1024} KB")


def lat_rows(h, below):
    """Rows south of latitude `below`."""
    lat = 90.0 - (np.arange(h) + 0.5) / h * 180.0
    return lat < below


if __name__ == "__main__":
    main()
