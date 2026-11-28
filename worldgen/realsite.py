"""Real-world terrain around world.json's geo point (default: KSC Shuttle Landing Facility).

Produces the same arrays as worldgen.terrain.generate() - float32 heightmap, RGBA8 land cover
(R forest, G farmland, B urban, A water depth [dm]) and the meta dict - from public data:

  * elevation : AWS open-data Terrain Tiles, "terrarium" PNG encoding
                https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png
                (USGS 3DEP / SRTM on land; used on land and for inland water levels only)
  * land cover: ESA WorldCover 10 m 2021 v200 (CC BY 4.0), AWS open data
                https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map/...
                (also the water mask; water depths are modelled from the distance to shore)

Georeferencing: texel centres are local ENU metres around the runway centre (world.json
runway.center_en, assumed [0, 0]) mapped to latitude / longitude with the azimuthal equidistant
projection on the local Gaussian sphere. Grid north is true north at the origin, so the runway's
true heading in world.json holds there; 100 km away the grid is rotated by the meridian
convergence (~0.5 deg), which nothing in the simulator can notice.

Downloads are cached under .cache/worldgen/ (see worldgen/fetch.py); the KSC box needs 225
terrarium tiles at zoom 11 (~11 MB) and two WorldCover tiles (~84 MB, mostly ocean); a desert
site needs similar tile counts but its WorldCover tiles are all land and several times larger.
Decoding needs Pillow and tifffile (requirements-worldgen.txt); the simulator itself never
imports this module.

Coastal and inland sites differ only where the data says so: no sea in the map switches the far
field to a level plateau (_fit_far_field_inland); the runway elevation in world.json must agree
with the DEM at the runway (the airport zone is flattened to it).
"""
from __future__ import annotations

import math
import time

import numpy as np
from scipy import ndimage

from . import fetch
from .noise import F32, smoothstep
from .terrain import far_height, flatten_airport

TERRARIUM = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
WORLDCOVER = ("https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map/"
              "ESA_WorldCover_10m_2021_v200_{tile}_Map.tif")
DEM_ZOOM = 11            # ~67 m pixels at 28.6 N: finer than the 100 m map texel
WC_LEVEL = 1             # WorldCover overview level: 1 = 20 m pixels (mode-resampled by ESA)
SUB = 4                  # land-cover samples per texel side (4 x 4 -> 25 m spacing)

# WorldCover classes
WC_TREE, WC_SHRUB, WC_GRASS, WC_CROP, WC_BUILT, WC_BARE = 10, 20, 30, 40, 50, 60
WC_SNOW, WC_WATER, WC_WETLAND, WC_MANGROVE, WC_MOSS = 70, 80, 90, 95, 100


class MissingDependency(RuntimeError):
    pass


def _require():
    try:
        import PIL  # noqa: F401
        import tifffile  # noqa: F401
    except ImportError as e:
        raise MissingDependency(
            f"the real-terrain world needs Pillow and tifffile ({e.name} is missing): "
            "pip install -r requirements-worldgen.txt") from None


def _corrupt(path, e):
    """A cached tile that does not decode was truncated or damaged on disk (fetch.py checks the
    length, but not older caches, disk errors or a killed copy). Left in place it would fail every
    build, so it is removed and the build fails like any other download problem; the next build
    fetches it again."""
    try:
        path.unlink()
    except OSError:
        pass
    return fetch.CorruptCache(f"cached file {path} is damaged ({type(e).__name__}: {e}); "
                            "deleted, it will be re-downloaded on the next build")


# ---------------------------------------------------------------- projection
def _sphere_radius(lat0):
    a, e2 = 6378137.0, 0.00669437999014
    s2 = math.sin(math.radians(lat0)) ** 2
    m = a * (1 - e2) / (1 - e2 * s2) ** 1.5
    n = a / math.sqrt(1 - e2 * s2)
    return math.sqrt(m * n)


def enu_to_latlon(E, N, lat0, lon0):
    """Inverse azimuthal equidistant projection (degrees)."""
    R = _sphere_radius(lat0)
    p0, l0 = math.radians(lat0), math.radians(lon0)
    rho = np.hypot(E, N) / R
    az = np.arctan2(E, N)
    sr, cr = np.sin(rho), np.cos(rho)
    lat = np.arcsin(np.clip(math.sin(p0) * cr + math.cos(p0) * sr * np.cos(az), -1.0, 1.0))
    lon = l0 + np.arctan2(np.sin(az) * sr * math.cos(p0), cr - math.sin(p0) * np.sin(lat))
    return np.degrees(lat), np.degrees(lon)


# ---------------------------------------------------------------- elevation (terrarium tiles)
def _merc(lat, lon, z):
    """Global pixel coordinates of the 256-px tile pyramid at zoom z."""
    n = 256.0 * 2 ** z
    x = (np.asarray(lon) + 180.0) / 360.0 * n
    y = (1.0 - np.arcsinh(np.tan(np.radians(lat))) / math.pi) / 2.0 * n
    return x, y


def _dem(lat, lon, log):
    from PIL import Image

    z = DEM_ZOOM
    px, py = _merc(lat, lon, z)
    tx0, tx1 = int(np.floor(px.min() / 256)), int(np.floor(px.max() / 256))
    ty0, ty1 = int(np.floor(py.min() / 256)), int(np.floor(py.max() / 256))
    # one tile of margin for the bilinear footprint at the box edge
    tx0, ty0, tx1, ty1 = tx0 - 1, ty0 - 1, tx1 + 1, ty1 + 1
    jobs = [(TERRARIUM.format(z=z, x=x, y=y), f"terrarium/{z}/{x}/{y}.png")
            for y in range(ty0, ty1 + 1) for x in range(tx0, tx1 + 1)]
    log(f"  elevation: terrarium z{z}, {len(jobs)} tiles")
    paths = fetch.fetch_many(jobs, missing_ok=True, log=log)
    W, H = (tx1 - tx0 + 1) * 256, (ty1 - ty0 + 1) * 256
    mosaic = np.full((H, W), np.nan, dtype=np.float32)
    for (_, rel) in jobs:
        p = paths[rel]
        x, y = rel.split("/")[2:]
        x, y = int(x), int(y[:-4])
        if p is None:
            continue
        try:
            with Image.open(p) as im:
                rgb = np.asarray(im.convert("RGB"), dtype=np.float32)
            if rgb.shape != (256, 256, 3):
                raise ValueError(f"tile is {rgb.shape[1]}x{rgb.shape[0]}, expected 256x256")
        except MemoryError:
            raise
        except Exception as e:
            raise _corrupt(p, e) from e
        mosaic[(y - ty0) * 256:(y - ty0 + 1) * 256, (x - tx0) * 256:(x - tx0 + 1) * 256] = \
            rgb[..., 0] * 256.0 + rgb[..., 1] + rgb[..., 2] / 256.0 - 32768.0
    # absent tiles are open ocean: fill with the nearest known value
    bad = np.isnan(mosaic)
    if bad.any():
        idx = ndimage.distance_transform_edt(bad, return_distances=False, return_indices=True)
        mosaic = mosaic[tuple(idx)]
    fx = px - tx0 * 256 - 0.5
    fy = py - ty0 * 256 - 0.5
    return ndimage.map_coordinates(mosaic, [fy, fx], order=1, mode="nearest").astype(F32)


# ---------------------------------------------------------------- land cover (ESA WorldCover)
def _wc_tile_name(lat_sw, lon_sw):
    ns = "N" if lat_sw >= 0 else "S"
    ew = "E" if lon_sw >= 0 else "W"
    return f"{ns}{abs(lat_sw):02d}{ew}{abs(lon_sw):03d}"


class _WcWindow:
    """Decoded window of one WorldCover 3 x 3 degree tile at overview level WC_LEVEL. Only the
    1024 px TIFF tiles that intersect the window are decoded (a full tile is 1.3 GB)."""

    def __init__(self, path, lat_sw, lon_sw, lat_lo, lat_hi, lon_lo, lon_hi):
        import tifffile

        self.lat_n, self.lon_w = lat_sw + 3, lon_sw
        with tifffile.TiffFile(path) as tf:
            page = tf.pages[WC_LEVEL]
            n = page.imagewidth
            self.d = 3.0 / n
            r0 = max(0, int((self.lat_n - lat_hi) / self.d) - 2)
            r1 = min(n, int((self.lat_n - lat_lo) / self.d) + 3)
            c0 = max(0, int((lon_lo - self.lon_w) / self.d) - 2)
            c1 = min(n, int((lon_hi - self.lon_w) / self.d) + 3)
            self.r0, self.c0 = r0, c0
            self.a = np.zeros((max(r1 - r0, 1), max(c1 - c0, 1)), dtype=np.uint8)
            tw, tl = page.tilewidth, page.tilelength
            ntx = (page.imagewidth + tw - 1) // tw
            fh = tf.filehandle
            for ty in range(r0 // tl, (r1 - 1) // tl + 1):
                for tx in range(c0 // tw, (c1 - 1) // tw + 1):
                    k = ty * ntx + tx
                    fh.seek(page.dataoffsets[k])
                    raw = fh.read(page.databytecounts[k])
                    if len(raw) != page.databytecounts[k]:
                        # a truncated file still opens (the COG header and overviews come first)
                        raise ValueError(f"TIFF tile {k} is cut short ({len(raw)} of "
                                         f"{page.databytecounts[k]} bytes)")
                    seg, _, _ = page.decode(raw, k)
                    seg = np.asarray(seg).reshape(tl, tw)
                    ys, xs = ty * tl, tx * tw
                    a0, a1 = max(r0, ys), min(r1, ys + tl)
                    b0, b1 = max(c0, xs), min(c1, xs + tw)
                    self.a[a0 - r0:a1 - r0, b0 - c0:b1 - c0] = seg[a0 - ys:a1 - ys, b0 - xs:b1 - xs]

    def sample(self, lat, lon):
        r = np.floor((self.lat_n - lat) / self.d).astype(np.int64) - self.r0
        c = np.floor((lon - self.lon_w) / self.d).astype(np.int64) - self.c0
        ok = (r >= 0) & (r < self.a.shape[0]) & (c >= 0) & (c < self.a.shape[1])
        out = np.zeros(lat.shape, dtype=np.uint8)
        out[ok] = self.a[r[ok], c[ok]]
        return out


def _landcover_fractions(world, Ec, lat0, lon0, log):
    """Per-texel fraction of each WorldCover class, from SUB x SUB samples per texel."""
    N = len(Ec)
    res = Ec[1] - Ec[0]
    # bounding box of the map in degrees (corners + edge midpoints are enough: the projection
    # is smooth and the box is small)
    h = Ec[-1] + res / 2
    edge = np.linspace(-h, h, 65)
    bx = np.concatenate([edge, edge, np.full(65, -h), np.full(65, h)])
    by = np.concatenate([np.full(65, -h), np.full(65, h), edge, edge])
    blat, blon = enu_to_latlon(bx, by, lat0, lon0)
    lat_lo, lat_hi = float(blat.min()) - 0.01, float(blat.max()) + 0.01
    lon_lo, lon_hi = float(blon.min()) - 0.01, float(blon.max()) + 0.01
    tiles = [(la, lo) for la in range(int(math.floor(lat_lo / 3)) * 3, int(math.floor(lat_hi / 3)) * 3 + 1, 3)
             for lo in range(int(math.floor(lon_lo / 3)) * 3, int(math.floor(lon_hi / 3)) * 3 + 1, 3)]
    jobs = [(WORLDCOVER.format(tile=_wc_tile_name(la, lo)), f"worldcover/{_wc_tile_name(la, lo)}.tif")
            for la, lo in tiles]
    log(f"  land cover: ESA WorldCover 2021, tiles {', '.join(_wc_tile_name(*t) for t in tiles)}")
    paths = fetch.fetch_many(jobs, workers=2, missing_ok=True, log=log)
    wins = []
    for (la, lo), (_, rel) in zip(tiles, jobs):
        if paths[rel] is not None:
            try:
                win = _WcWindow(paths[rel], la, lo, lat_lo, lat_hi, lon_lo, lon_hi)
            except MemoryError:
                raise
            except Exception as e:
                raise _corrupt(paths[rel], e) from e
            wins.append(((la, lo), win))
    if not wins:
        raise fetch.FetchError("no WorldCover tile covers the map")
    log(f"    decoded {sum(w.a.size for _, w in wins) / 1e6:.0f} Mpx of {wins[0][1].d * 111320:.0f} m pixels")

    # In hot deserts WorldCover's snow / ice class is bright gypsum, salt or playa crust (White
    # Sands, dry lakes), not snow. It is kept as its own class here so the ground layer can paint
    # it white; generate() folds it into bare ground for everything else.
    classes = [0, WC_TREE, WC_SHRUB, WC_GRASS, WC_CROP, WC_BUILT, WC_BARE, WC_WATER, WC_WETLAND, WC_MANGROVE,
               WC_SNOW]
    lut = np.zeros(256, dtype=np.uint8)          # unknown classes (moss) -> grass
    lut[:] = classes.index(WC_GRASS)
    for i, c in enumerate(classes):
        lut[c] = i
    frac = np.zeros((len(classes), N, N), dtype=F32)
    off = (np.arange(SUB) + 0.5) / SUB - 0.5
    ox, oy = np.meshgrid(off * res, off * res)
    ox, oy = ox.ravel(), oy.ravel()
    chunk = 64
    for r0 in range(0, N, chunk):
        rows = Ec[r0:r0 + chunk]
        E = Ec[None, :, None] + ox[None, None, :]
        Nn = rows[:, None, None] + oy[None, None, :]
        E, Nn = np.broadcast_arrays(E, Nn)
        lat, lon = enu_to_latlon(E, Nn, lat0, lon0)
        cls = np.zeros(lat.shape, dtype=np.uint8)
        for (la, lo), w in wins:
            m = (lat >= la) & (lat < la + 3) & (lon >= lo) & (lon < lo + 3)
            if m.any():
                cls[m] = w.sample(lat[m], lon[m])
        ci = lut[cls]
        for i in range(len(classes)):
            frac[i, r0:r0 + chunk] = (ci == i).mean(axis=-1)
    return {c: frac[i] for i, c in enumerate(classes)}


# ---------------------------------------------------------------- far field fit
def _fit_far_field(h, sea, Ec):
    """Straight-line coast for the analytic far field beyond the map, fitted to where the open
    sea starts in the outer 25 km of rows; the land rises gently inland and has no mountains."""
    N = len(Ec)
    L = Ec[-1] - Ec[0] + (Ec[1] - Ec[0])
    ys, xs = [], []
    band = int(25000.0 / (L / N))
    for r in list(range(0, band)) + list(range(N - band, N)):
        land = np.nonzero(~sea[r])[0]
        if len(land) and land[-1] < N - 1:
            ys.append(Ec[r])
            xs.append(Ec[land[-1]])
    if len(ys) >= 10:
        slope, x0 = np.polyfit(np.array(ys), np.array(xs), 1)
    else:
        slope, x0 = 0.0, 14000.0
    inland = h[~sea]
    rise = float(np.clip(np.percentile(inland, 90) / 100000.0, 0.0, 0.002)) if inland.size else 0.0009
    return {"coast_x0": float(x0), "coast_slope": float(slope), "coast_wiggle": 0.35,
            "land_rise": rise, "hills": 0.12, "mountains": 0.0}


INLAND_COAST_X0 = 1.0e7     # far-field "coast" for a map without sea: 10,000 km east


def _fit_far_field_inland(h, Ec):
    """Far field for a map with no sea along its east side (desert basin, high plateau). far_height() can only
    describe land rising from a 6 m coast, and the renderer mirrors it in GLSL, so instead of a
    new formula the coast is moved 10,000 km east: inside the view range the land term then is a
    constant level (it tilts by ~1 % of that level across 200 km, invisible), set to the median
    height of the map's outer ring. The ring's spread sets the amplitude of the formula's
    'mountains' undulation (13 km / 9 km sines) so a ring of desert ranges does not end in a
    flat plain, while the mean level stays the ring median. The 'hills' term would follow the
    distance to the coast, which is meaningless here, so it is off. Float32 (GLSL) precision
    at 1e7 m is ~1 m in the distance, i.e. ~1e-4 m in height."""
    res = Ec[1] - Ec[0]
    ring = max(2, int(3000.0 / res))
    edge = np.zeros(h.shape, dtype=bool)
    edge[:ring] = edge[-ring:] = True
    edge[:, :ring] = edge[:, -ring:] = True
    # a sea in a corner (the Pacific off Malibu in Edwards' map) must not pull the level down
    hr = h[edge & (h > 0.0)]
    if hr.size == 0:
        hr = h[edge]
    level = float(np.median(hr))
    spread = float(np.percentile(hr, 90) - np.percentile(hr, 10))
    mountains = float(np.clip(0.5 * spread / 700.0, 0.0, 0.6))
    # far_height: 6 + land_rise * (x0 - x - 5000) + mountains * (1500 +- 700) at x ~ 0
    rise = (level - 6.0 - 1500.0 * mountains) / (INLAND_COAST_X0 - 5000.0)
    return {"coast_x0": INLAND_COAST_X0, "coast_slope": 0.0, "coast_wiggle": 0.0,
            "land_rise": float(rise), "hills": 0.0, "mountains": mountains}


# ---------------------------------------------------------------- main entry
def generate(world: dict, log=print):
    _require()
    t0 = time.time()
    geo = world["geo"]
    lat0, lon0 = float(geo["lat"]), float(geo["lon"])
    N = int(world["map"]["size"])
    L = float(world["map"]["extent"])
    res = L / N
    Ec = (-L / 2 + (np.arange(N) + 0.5) * res).astype(np.float64)
    X, Y = np.meshgrid(Ec, Ec)          # X[row, col] = east(col), Y[row, col] = north(row)
    log(f"  real terrain {N}x{N} @ {res:.0f} m/texel around {geo.get('name', '')} "
        f"({lat0:.4f}, {lon0:.4f})")
    lat, lon = enu_to_latlon(X, Y, lat0, lon0)
    dem = _dem(lat, lon, log)
    log(f"  elevation done {time.time()-t0:.1f}s, DEM {dem.min():.0f}..{dem.max():.0f} m")
    fr = _landcover_fractions(world, Ec, lat0, lon0, log)
    snow = fr.pop(WC_SNOW)                  # gypsum / salt in a desert: bare ground everywhere below
    fr[WC_BARE] = fr[WC_BARE] + snow
    log(f"  land cover done {time.time()-t0:.1f}s")

    # ---- water: WorldCover "permanent water" plus its no-data class, which is the open ocean
    # (the terrain tiles are no help offshore: many ocean tiles at this zoom are a flat 0 m and
    # the rest are coarse ETOPO patches with visible rectangular seams)
    wf = fr[WC_WATER] + fr[0]
    water = wf >= 0.5
    lab, nlab = ndimage.label(water)
    border = np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
    med = ndimage.median(dem, lab, index=np.arange(1, nlab + 1)) if nlab else np.zeros(0)
    # sea level: the ocean and everything tidal (the lagoons reach it through the inlets and
    # read ~0 m in the DEM); other bodies keep their own surface (inland lakes, upper rivers)
    sea_lab = np.zeros(nlab + 1, dtype=bool)
    sea_lab[1:] = med < 1.0
    sea_lab[border[border > 0]] |= np.asarray(med)[border[border > 0] - 1] < 2.0
    sea = sea_lab[lab] & water
    inland = water & ~sea
    # inland surface: water-weighted local mean of the DEM over that water body
    num = ndimage.gaussian_filter(np.where(inland, dem, 0.0).astype(F32), 4.0)
    den = ndimage.gaussian_filter(inland.astype(F32), 4.0)
    surf = np.where(inland, num / np.maximum(den, 1e-6), 0.0).astype(F32)
    surf = np.maximum(surf, 0.0)
    # depth from the distance to the shore: lagoons, rivers and lakes stay shallow (the Indian
    # and Banana Rivers are 1-3 m deep), the open ocean - whatever survives an opening by 2 km
    # and touches the map border - shelves off like the Florida shelf (~17 m 10 km out)
    dshore = ndimage.distance_transform_edt(water, sampling=res).astype(F32)
    depth = np.clip(0.6 + 0.0025 * dshore, 0.6, 3.0).astype(F32)
    core = dshore > 2000.0                      # erosion by a 2 km disk
    clab, _ = ndimage.label(core)
    edge_ids = np.unique(np.concatenate([clab[0], clab[-1], clab[:, 0], clab[:, -1]]))
    open_core = np.isin(clab, edge_ids[edge_ids > 0])
    ocean = (ndimage.distance_transform_edt(~open_core, sampling=res) <= 2000.0) & sea
    shelf = (1.0 + 12.0 * (1.0 - np.exp(-dshore / 3000.0)) + 0.0004 * dshore).astype(F32)
    depth = np.where(ocean, np.maximum(depth, shelf), depth)
    bed = (surf - depth).astype(F32)
    # land never dips below the sea (the shader would flood it) and stays a little above the
    # surface of any adjacent inland water
    near_surf = ndimage.maximum_filter(surf, size=3)
    land_h = np.maximum(dem, np.maximum(0.35, near_surf + 0.3))
    h = np.where(water, bed, land_h).astype(F32)
    # standing water above sea level is stored as depth (the sea is wet where h < 0)
    wdepth = np.where(inland & (surf > 0.05), surf - h, 0.0).astype(F32)
    log(f"  water: {sea.mean()*100:.1f}% sea level, {inland.mean()*100:.2f}% inland "
        f"({nlab} bodies) {time.time()-t0:.1f}s")

    # ---- airport flat zone (same rule as the procedural world)
    h, wdepth, ap_zone = flatten_airport(world, X, Y, h, wdepth)

    # ---- blend into the analytic far field at the map border
    edge = np.maximum(np.abs(X), np.abs(Y))
    seaish = sea | (h < 0)
    # far_height() can only put the sea east of a (tilted) coast line. Edwards' map has the
    # Pacific in its SW corner and nothing east, where the coast fit would find no coast and
    # fall back to its default 14 km east of the runway, dropping the whole eastern far field
    # to -150 m; so the coast fit is used only when the sea really lines the east border.
    east_sea = float(seaish[:, -max(2, int(3000.0 / res)):].mean())
    if east_sea >= 0.25:
        far = _fit_far_field(h, seaish, Ec)
        b = smoothstep(L / 2 - 6000.0, L / 2 - 800.0, edge).astype(F32)
        wfade = smoothstep(L / 2 - 6000.0, L / 2 - 3000.0, edge)
    else:
        # inland (or sea only on another side, which then just meets the plateau at the map
        # border, 100+ km out): the far field is a level, and the real border may be a
        # mountain range 1-2 km above it, so the blend is as wide as the procedural world's
        # (12.5 km) instead of 5 km to keep that ramp below ~15 %.
        far = _fit_far_field_inland(h, Ec)
        b = smoothstep(L / 2 - 14000.0, L / 2 - 1500.0, edge).astype(F32)
        # lakes must be gone before their bed starts to move with the blend
        wfade = smoothstep(L / 2 - 17000.0, L / 2 - 14000.0, edge)
    h = (h * (1.0 - b) + far_height(X, Y, far) * b).astype(F32)
    wdepth *= (1.0 - wfade).astype(F32)
    log(f"  far field: {', '.join(f'{k} {v:g}' for k, v in far.items())}")

    # ---- land cover channels
    # Shrubland counts as thin forest: right for the Florida scrub (saw palmetto, scrub oak) but
    # not for desert scrub (creosote bush 1 m high, 10-20 % ground cover), which would otherwise
    # turn the Mojave into open woodland; sites.json sets the weight per site.
    shrub_w = float(world.get("landcover", {}).get("shrub_as_forest", 0.4))
    forest = fr[WC_TREE] + 0.85 * fr[WC_MANGROVE] + shrub_w * fr[WC_SHRUB]
    farm = fr[WC_CROP].copy()
    urban = 0.9 * fr[WC_BUILT]
    wet = (wdepth > 0.05) | (h < 0.0)
    for arr in (forest, farm, urban):
        arr[wet] = 0.0
        arr[ap_zone] = 0.0
    forest *= (1.0 - 0.8 * urban)
    farm *= (1.0 - urban)
    lc_fade = 1.0 - b
    lc = np.zeros(h.shape + (4,), dtype=np.uint8)
    lc[..., 0] = np.clip(forest * lc_fade * 255.0, 0, 255).astype(np.uint8)
    lc[..., 1] = np.clip(farm * lc_fade * 255.0, 0, 255).astype(np.uint8)
    lc[..., 2] = np.clip(urban * lc_fade * 255.0, 0, 255).astype(np.uint8)
    lc[..., 3] = np.clip(np.round(wdepth * 10.0), 0, 255).astype(np.uint8)
    log(f"  landcover done {time.time()-t0:.1f}s, h range {h.min():.0f}..{h.max():.0f} m")

    # ---- ground layer, only for sites whose world asks for it ("ground": desert palette). The
    # RGBA land cover reads bare desert, dry grass and scrub all as "nothing", which the renderer
    # paints as green grass; this layer says where the ground is bare and where it is a bright
    # crust. Crust = WorldCover's snow class (gypsum dunes, salt) or bare ground that is a dry
    # lakebed: flat over 300 m (lakebeds vary < 1 m, desert fans and plains > 2 m) and within a
    # few metres of the lowest ground 2 km around (a sump, not a gently sloping plain).
    ground = None
    if world.get("ground"):
        bare = np.clip(fr[WC_BARE], 0.0, 1.0)
        rel = ndimage.maximum_filter(dem, 3) - ndimage.minimum_filter(dem, 3)
        low = dem - ndimage.minimum_filter(dem, 41)
        # level over 500 m (< 0.5 m): a lakebed even where it is not the lowest ground around, or
        # a void the DEM filled flat - which here are the White Sands dunes and playas
        level = ndimage.maximum_filter(dem, 5) - ndimage.minimum_filter(dem, 5) < 0.5
        sump = np.maximum(np.clip((4.0 - low) / 2.0, 0.0, 1.0), level)
        flat = np.clip((2.0 - rel) / 1.2, 0.0, 1.0) * sump
        crust = np.maximum(snow, bare * flat)
        # a basin floor that is all gypsum (White Sands: dunes up to ~15 m high, which the flatness
        # test misses, and ESA's classes change at a tile edge across the dune field): every bare
        # texel below height h within radius of center_en is crust. The rest of the basin floor
        # lies as low but is ordinary desert, hence the circle.
        cb = world["ground"].get("crust_basin")
        if cb:
            r = np.hypot(X - cb["center_en"][0], Y - cb["center_en"][1])
            inside = np.clip((float(cb["radius"]) - r) / 3000.0, 0.0, 1.0)
            crust = np.maximum(crust, bare * inside * np.clip((float(cb["h"]) - dem) / 5.0 + 0.5, 0.0, 1.0))
        keep = (1.0 - urban) * lc_fade
        keep[wet] = 0.0
        ground = np.zeros(h.shape + (2,), dtype=np.uint8)
        ground[..., 0] = np.clip(bare * keep * 255.0, 0, 255).astype(np.uint8)
        ground[..., 1] = np.clip(crust * keep * 255.0, 0, 255).astype(np.uint8)
        log(f"  ground layer: bare {bare.mean() * 100:.0f}%, crust {crust.mean() * 100:.1f}%")

    meta = {
        "size": N,
        "extent": L,
        "texel": res,
        "site": "real",
        "geo": {"name": geo.get("name", ""), "lat": lat0, "lon": lon0},
        "projection": "azimuthal equidistant on the local Gaussian sphere, origin = runway centre, "
                      "grid north = true north at the origin",
        "sources": {
            "elevation": f"AWS Terrain Tiles (terrarium) zoom {DEM_ZOOM}",
            "landcover": f"ESA WorldCover 10 m 2021 v200 (CC BY 4.0), overview level {WC_LEVEL}",
        },
        "h_min": float(h.min()),
        "h_max": float(h.max()),
        "runway_elevation": float(world["runway"]["elevation"]),
        "towns": [],
        "rivers": [],
        "lakes": [],
        "far_field": far,
        "_far_field_doc": "parameters of worldgen/terrain.py far_height(); mirrored in web/js/render/terrain.js",
        # the procedural shader paints sand / mud below 4 m; half of Merritt Island is lower
        # than that, so the real site keeps the sand to the waterline
        "shore_sand_height": 1.2,
        "landcover_channels": "R forest, G farmland, B urban, A water depth [dm]",
        # the RGBA channels cannot say "bare desert" (bare and grass both read as zero); the
        # renderer can use this to pick a ground palette for the whole site
        "worldcover_percent": {str(c): round(float(f.mean()) * 100.0, 2) for c, f in fr.items()},
        "build_seconds": round(time.time() - t0, 1),
    }
    if ground is not None:
        meta["ground"] = {"file": "terrain_ground.u8", "channels": "RG8: R bare ground, G bright crust "
                          "(dry lakebed, gypsum, salt); fractions 0..255"}
    return h, lc, meta, ground
