"""Satellite ground imagery for a real site (optional: python -m worldgen.build --imagery [--field id]).

Source: ESA WorldCover Sentinel-2 median L2A (RGBNIR) composite 2021, 10 m, CC BY 4.0
  https://esa-worldcover-s2.s3.eu-central-1.amazonaws.com/rgbnir/2021/N28/ESA_WorldCover_10m_2021_v200_N28W081_S2RGBNIR.tif
  "ESA WorldCover project 2021 / Contains modified Copernicus Sentinel data (2021) processed by ESA WorldCover
  consortium".  Chosen because it is free for any use with attribution (the licence is written into every file),
  needs no account or key, and is a cloud-free annual median of atmospherically corrected (L2A) surface reflectance:
  the values are real albedos for the renderer's physically based lighting, without the colour grading and the
  non-commercial clause of the popular "cloudless" mosaics.  It is the same producer and bucket family as the land
  cover the terrain is already built from, so both agree on the coastline.

The files are cloud-optimised GeoTIFFs of 1 x 1 degree (EPSG:4326, 12000 px, 4 x uint16 bands, overviews every
factor 2, 1024 px internal tiles, ~600 MB each).  Only the internal tiles a level needs are fetched, with HTTP range
requests (worldgen/fetch.py fetch_range), and cached under .cache/worldgen/s2rgbnir/.

Three nested levels around the runway centre, each 2048 x 2048 texels, resampled onto the world's azimuthal
equidistant grid (realsite.enu_to_latlon):
    near  10 m  20.5 km box  (overview 0, the native 10 m)   - the airport, final approach, HAC
    mid   40 m  81.9 km box  (overview 2)                    - the approach from altitude
    far  100 m  the whole 204.8 km map (overview 3, 80 m)    - same grid as the land cover
Written as RGBA WebP (sRGB-encoded reflectance, alpha 0 where the composite has no data: open sea) next to the
other site files, described by imagery.json; terrain_meta.json gets an "imagery" entry the web client looks for.
Without that entry (no --imagery build) the client renders the land-cover shading exactly as before.
"""
from __future__ import annotations

import io
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy import ndimage

from . import fetch

S2_URL = ("https://esa-worldcover-s2.s3.eu-central-1.amazonaws.com/rgbnir/{year}/{lat}/"
          "ESA_WorldCover_10m_{year}_{ver}_{tile}_S2RGBNIR.tif")
# 2021 first; the 2020 composite only fills what 2021 left without data. Its cloud screening took the brightest
# gypsum of White Sands (and similar salt / snow-bright ground) for cloud in some pixels of each year, and the two
# years' gaps differ, so together they cover far more of it.
YEARS = ((2021, "v200"), (2020, "v100"))
SOURCE = "ESA WorldCover Sentinel-2 median L2A (RGBNIR) composite 2021 (gaps: 2020), 10 m (CC BY 4.0)"
ATTRIBUTION = ("ESA WorldCover project 2020, 2021 / Contains modified Copernicus Sentinel data (2020, 2021) "
               "processed by ESA WorldCover consortium")
# name, texels per side, metres per texel, COG overview level read for it
LEVELS = (("near", 2048, 10.0, 0), ("mid", 2048, 40.0, 2), ("far", 2048, 100.0, 3))
FORMAT_VERSION = 2          # 2: 2020 composite fills the 2021 gaps
HEAD_BYTES = 1 << 16          # the COG header (IFDs of all overviews + tile tables) sits in the first 64 KB


def _tile_name(lat_sw: int, lon_sw: int) -> tuple[str, str]:
    ns = "N" if lat_sw >= 0 else "S"
    ew = "E" if lon_sw >= 0 else "W"
    lat = f"{ns}{abs(lat_sw):02d}"
    return lat, f"{lat}{ew}{abs(lon_sw):03d}"


class _Head(io.RawIOBase):
    """The cached first bytes of a COG as a file for tifffile (it only parses the IFDs from it; the image tiles are
    fetched separately). Reports a huge size so tile offsets beyond the head are not taken as corrupt."""

    def __init__(self, data: bytes):
        self.data, self.pos = data, 0

    def readable(self): return True
    def seekable(self): return True
    def tell(self): return self.pos

    def seek(self, off, whence=0):
        self.pos = off if whence == 0 else self.pos + off if whence == 1 else (1 << 40) + off
        return self.pos

    def read(self, n=-1):
        if n is None or n < 0:
            n = len(self.data) - self.pos
        if self.pos + n > len(self.data):
            # the parser wanted something past the cached head: say so instead of handing it short data
            raise EOFError("COG header larger than the cached head")
        out = self.data[self.pos:self.pos + n]
        self.pos += len(out)
        return out

    def readinto(self, b):
        d = self.read(len(b))
        b[:len(d)] = d
        return len(d)


class _Cog:
    """One 1 x 1 degree composite file: its header, and windows of an overview level decoded on demand."""

    def __init__(self, lat_sw: int, lon_sw: int, year: int = 2021, ver: str = "v200"):
        import tifffile

        self.lat_sw, self.lon_sw = lat_sw, lon_sw
        lat, tile = _tile_name(lat_sw, lon_sw)
        self.tile = tile
        self.url = S2_URL.format(year=year, ver=ver, lat=lat, tile=tile)
        self.rel = f"s2rgbnir/{tile}" if year == 2021 else f"s2rgbnir/{year}/{tile}"
        self.ok = False
        head = fetch.fetch_range(self.url, 0, HEAD_BYTES, f"{self.rel}/head.bin")
        if head is None:
            return                                      # no composite here (open ocean)
        try:
            self.tf = tifffile.TiffFile(_Head(head.read_bytes()))
            self.pages = list(self.tf.pages)
            _ = [p.dataoffsets for p in self.pages]
        except Exception as e:
            try:
                head.unlink()
            except OSError:
                pass
            raise fetch.CorruptCache(f"COG header of {tile} unreadable ({type(e).__name__}: {e}); deleted, "
                                     "re-downloaded on the next build") from e
        self.ok = True

    def tiles_for(self, level: int, r0: int, r1: int, c0: int, c1: int):
        """(k, offset, count) of the internal tiles covering rows r0..r1 / cols c0..c1 (inclusive) of a level."""
        p = self.pages[level]
        tw, tl = p.tilewidth, p.tilelength
        ntx = (p.imagewidth + tw - 1) // tw
        nty = (p.imagelength + tl - 1) // tl
        out = []
        for ty in range(max(0, r0 // tl), min(nty - 1, r1 // tl) + 1):
            for tx in range(max(0, c0 // tw), min(ntx - 1, c1 // tw) + 1):
                k = ty * ntx + tx
                out.append((k, int(p.dataoffsets[k]), int(p.databytecounts[k])))
        return out

    def window(self, level: int, r0: int, r1: int, c0: int, c1: int, raw_tiles: dict) -> np.ndarray:
        """uint16 (rows, cols, 4) of the window, zeros where nothing was fetched."""
        p = self.pages[level]
        tw, tl = p.tilewidth, p.tilelength
        ntx = (p.imagewidth + tw - 1) // tw
        a = np.zeros((r1 - r0 + 1, c1 - c0 + 1, 4), dtype=np.uint16)
        for k, path in raw_tiles.items():
            if path is None:
                continue
            raw = path.read_bytes()
            try:
                seg, _, _ = p.decode(raw, k)
                seg = np.asarray(seg).reshape(tl, tw, -1)[..., :4]
            except Exception as e:
                try:
                    path.unlink()
                except OSError:
                    pass
                raise fetch.CorruptCache(f"cached tile {path} does not decode ({type(e).__name__}: {e}); "
                                         "deleted, re-downloaded on the next build") from e
            ty, tx = divmod(k, ntx)
            ys, xs = ty * tl, tx * tw
            ya, yb = max(r0, ys), min(r1 + 1, ys + tl, p.imagelength)
            xa, xb = max(c0, xs), min(c1 + 1, xs + tw, p.imagewidth)
            if ya < yb and xa < xb:
                a[ya - r0:yb - r0, xa - c0:xb - c0] = seg[ya - ys:yb - ys, xa - xs:xb - xs]
        return a


def _srgb(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1.0 / 2.4) - 0.055)


def _level(name, n, res, ov, lat0, lon0, cogs_by_year, log):
    """Resample one level onto the ENU grid: (n, n, 4) uint8 RGBA, row 0 = north (image order)."""
    from .realsite import enu_to_latlon

    half = n * res / 2.0
    c = -half + (np.arange(n) + 0.5) * res
    E, N = np.meshgrid(c, c[::-1])                       # image rows run north -> south
    lat, lon = enu_to_latlon(E, N, lat0, lon0)
    acc = np.zeros((n, n, 3), dtype=np.float32)
    wsum = np.zeros((n, n), dtype=np.float32)
    for yi, cogs in enumerate(cogs_by_year):
        need = wsum < 0.999
        if yi > 0:
            # a later year only where the earlier ones left a gap (and a ring around it, for the blend)
            need = ndimage.binary_dilation(need, iterations=2)
            if not need.any():
                break
        _accumulate(name, ov, lat, lon, cogs, need, acc, wsum, log)
    ok = wsum > 1e-3
    refl = np.zeros((n, n, 3), dtype=np.float32)
    refl[ok] = acc[ok] / wsum[ok, None] * 1e-4                          # surface reflectance
    alpha = np.clip(wsum, 0.0, 1.0)
    rgba = np.zeros((n, n, 4), dtype=np.uint8)
    # premultiplied by the coverage (black where there is no data) so the GPU's filtering never pulls a
    # no-data colour into the edge of the land; the shader divides by alpha
    rgba[..., :3] = np.round(_srgb(refl * alpha[..., None]) * 255.0).astype(np.uint8)
    rgba[..., 3] = np.round(alpha * 255.0).astype(np.uint8)
    stats = {"coverage": round(float(ok.mean()), 4),
             "median_reflectance": [round(float(np.median(refl[ok][:, b])), 4) if ok.any() else 0.0 for b in range(3)]}
    return rgba, stats


def _accumulate(name, ov, lat, lon, cogs, need, acc, wsum, log):
    """Add one year's composite to the pixels in need: acc += value x weight, wsum += weight, the weight being
    the data coverage of the bilinear footprint times what the pixel still lacks."""
    jobs, plans = [], []
    for key, cog in cogs.items():
        if not cog.ok:
            continue
        m = (lat >= cog.lat_sw) & (lat < cog.lat_sw + 1) & (lon >= cog.lon_sw) & (lon < cog.lon_sw + 1) & need
        if not m.any():
            continue
        p = cog.pages[ov]
        d = 1.0 / p.imagewidth                           # degrees per pixel of this overview
        rows = (cog.lat_sw + 1 - lat[m]) / d - 0.5
        cols = (lon[m] - cog.lon_sw) / d - 0.5
        r0, r1 = max(0, int(math.floor(rows.min())) - 1), min(p.imagelength - 1, int(math.ceil(rows.max())) + 1)
        c0, c1 = max(0, int(math.floor(cols.min())) - 1), min(p.imagewidth - 1, int(math.ceil(cols.max())) + 1)
        tiles = cog.tiles_for(ov, r0, r1, c0, c1)
        plans.append((cog, m, rows, cols, r0, r1, c0, c1, tiles))
        jobs += [(cog.url, off, cnt, f"{cog.rel}/L{ov}_{k}.bin") for k, off, cnt in tiles]
    todo = [j for j in jobs if not fetch.cached(j[3]).exists()]
    if todo:
        log(f"    {name} {cogs and next(iter(cogs.values())).url.split('/')[-3]}: fetching {len(todo)} of {len(jobs)} image tiles ({sum(j[2] for j in todo) / 1e6:.0f} MB)")
    with ThreadPoolExecutor(max_workers=6) as ex:
        paths = dict(zip([j[3] for j in jobs], ex.map(lambda j: fetch.fetch_range(*j), jobs)))
    for cog, m, rows, cols, r0, r1, c0, c1, tiles in plans:
        win = cog.window(ov, r0, r1, c0, c1, {k: paths[f"{cog.rel}/L{ov}_{k}.bin"] for k, _, _ in tiles})
        valid = (win[..., :3].min(axis=-1) > 0).astype(np.float32)        # 0 = no data
        coords = [rows - r0, cols - c0]
        wv = ndimage.map_coordinates(valid, coords, order=1, mode="nearest")
        # what this year may still add: the first year everything, later ones the missing part
        room = np.clip(1.0 - wsum[m], 0.0, 1.0)
        k = wv * room / np.maximum(wv, 1e-6)
        for b in range(3):
            v = ndimage.map_coordinates(win[..., b].astype(np.float32) * valid, coords, order=1, mode="nearest")
            acc[..., b][m] += v * k
        wsum[m] += wv * k


def _world_key(world: dict) -> str:
    import hashlib
    g = world["geo"]
    key = json.dumps({"lat": g["lat"], "lon": g["lon"], "map": world["map"], "v": FORMAT_VERSION,
                      "levels": LEVELS}, sort_keys=True)
    return hashlib.sha1(key.encode()).hexdigest()[:16]


def current(data: Path, world: dict) -> dict | None:
    """The imagery.json of data/ if it was built for this world and its files are all there."""
    p = data / "imagery.json"
    if not p.exists():
        return None
    try:
        im = json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return None
    if im.get("key") != _world_key(world) or not all((data / lv["file"]).exists() for lv in im.get("levels", [])):
        return None
    return im


def attach(data: Path, world: dict, meta: dict) -> dict:
    """Put the imagery entry into a terrain meta dict when matching imagery exists (the terrain build rewrites
    terrain_meta.json; an imagery build done earlier must survive that)."""
    im = current(data, world)
    if im is not None:
        meta["imagery"] = {k: im[k] for k in ("levels", "source", "attribution", "encoding")}
    return meta


def build(world: dict, data: Path, force: bool = False, log=print) -> dict:
    """Fetch, resample and write the three levels into data/; returns the imagery.json dict."""
    from PIL import Image

    if not force:
        im = current(data, world)
        if im is not None:
            log("[imagery] up to date")
            _patch_meta(data, im)
            return im
    t0 = time.time()
    geo = world["geo"]
    lat0, lon0 = float(geo["lat"]), float(geo["lon"])
    from .realsite import enu_to_latlon
    # 1-degree files touched by the whole map (corners + edge points of the far level's box)
    half = LEVELS[-1][1] * LEVELS[-1][2] / 2.0
    edge = np.linspace(-half, half, 65)
    bx = np.concatenate([edge, edge, np.full(65, -half), np.full(65, half)])
    by = np.concatenate([np.full(65, -half), np.full(65, half), edge, edge])
    blat, blon = enu_to_latlon(bx, by, lat0, lon0)
    cells = [(la, lo) for la in range(int(math.floor(blat.min())), int(math.floor(blat.max())) + 1)
             for lo in range(int(math.floor(blon.min())), int(math.floor(blon.max())) + 1)]
    log(f"[imagery] {SOURCE}: {len(cells)} 1-degree files around ({lat0:.4f}, {lon0:.4f})")
    with ThreadPoolExecutor(max_workers=6) as ex:
        cogs_by_year = [dict(zip(cells, ex.map(lambda c, y=y, v=v: _Cog(*c, y, v), cells))) for y, v in YEARS]
    missing = [cog.tile for cog in cogs_by_year[0].values() if not cog.ok]
    if missing:
        log(f"    no composite for {', '.join(missing)} (sea): procedural ground there")
    levels, stats = [], {}
    data.mkdir(parents=True, exist_ok=True)
    for name, n, res, ov in LEVELS:
        t1 = time.time()
        rgba, st = _level(name, n, res, ov, lat0, lon0, cogs_by_year, log)
        fn = f"terrain_sat_{name}.webp"
        buf = io.BytesIO()
        Image.fromarray(rgba, "RGBA").save(buf, "WEBP", quality=92, method=5, exact=True)
        (data / fn).write_bytes(buf.getvalue())
        levels.append({"name": name, "file": fn, "size": n, "res": res, "half": n * res / 2.0, "center": [0.0, 0.0]})
        stats[name] = dict(st, bytes=len(buf.getvalue()), seconds=round(time.time() - t1, 1))
        log(f"    {name}: {n}x{n} @ {res:g} m, coverage {st['coverage'] * 100:.0f}%, median reflectance "
            f"{st['median_reflectance']}, {len(buf.getvalue()) / 1e6:.1f} MB, {time.time() - t1:.1f} s")
    im = {"key": _world_key(world), "source": SOURCE, "attribution": ATTRIBUTION,
          "encoding": "RGBA8 WebP: sRGB-encoded surface reflectance premultiplied by alpha (data coverage); "
                      "image row 0 = north edge of the box",
          "levels": levels, "stats": stats, "build_seconds": round(time.time() - t0, 1)}
    (data / "imagery.json").write_text(json.dumps(im, indent=1), encoding="utf-8")
    _patch_meta(data, im)
    log(f"[imagery] done in {time.time() - t0:.1f} s -> {data}")
    return im


def _patch_meta(data: Path, im: dict):
    p = data / "terrain_meta.json"
    if not p.exists():
        return
    meta = json.loads(p.read_text(encoding="utf-8"))
    entry = {k: im[k] for k in ("levels", "source", "attribution", "encoding")}
    if meta.get("imagery") != entry:
        meta["imagery"] = entry
        p.write_text(json.dumps(meta), encoding="utf-8")
