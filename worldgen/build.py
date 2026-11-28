"""Builds (and caches) every generated asset the web client and the simulator need.

    python -m worldgen.build [--force] [--site real|procedural] [--field ksc|edw|wssh|...]

--site is the terrain source and defaults to shared/world.json "site": "real" builds the terrain
from public elevation / land-cover data around world.json "geo" (worldgen/realsite.py, downloads
cached in .cache/), "procedural" is the noise-generated world (worldgen/terrain.py).

--field is the landing site (shared/sites.json). The default field is world.json itself and is
built into web/data/ exactly as before; any other field is world.json with that field's overrides
merged in (site_world()) and is built into web/data/sites/<id>/.

Files written to web/data/ (and, for another field, to web/data/sites/<id>/):
  terrain_height.f32    float32 LE heightmap (size x size, row 0 = south)
  terrain_landcover.u8  RGBA8 land cover (same grid)
  terrain_meta.json     metadata
  cloud_weather.u8      512^2 RGBA8 weather map (the 3-D cloud noise is generated in the browser)
  assets.json           manifest (versions / sizes) read by the web client
  world.json            (other fields only) the merged world definition of that field
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "web" / "data"
WORLD = ROOT / "shared" / "world.json"
SITES = ROOT / "shared" / "sites.json"
ASSET_VERSION = 5          # 5: departure airports of the jet-ferry flights flattened (sites.json "airports")
# How long a failed real-site build is remembered (see _fallback_recent).
FALLBACK_RETRY_S = 6 * 3600


def _load_world():
    with open(WORLD, "r", encoding="utf-8") as f:
        return json.load(f)


# ---------------------------------------------------------------- landing sites ("fields")
def load_sites() -> dict:
    """shared/sites.json as {"default": id, "sites": [...]}; a missing file means KSC only, so
    the repo keeps working without it."""
    if not SITES.exists():
        return {"default": "ksc", "sites": [{"id": "ksc", "name": "KSC", "world": {}}]}
    with open(SITES, "r", encoding="utf-8") as f:
        return json.load(f)


def default_field() -> str:
    return load_sites().get("default", "ksc")


def _deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def field_dir(field_id: str | None = None) -> Path:
    """Asset directory of a field: web/data/ for the default one, web/data/sites/<id>/ else."""
    if field_id is None or field_id == default_field():
        return DATA
    return DATA / "sites" / field_id


def site_world(field_id: str | None = None) -> dict:
    """world.json with the field's overrides from sites.json merged in. The default field (or
    None) returns world.json unchanged. map.files is pointed at the field's own directory so
    sim/terrain.py can load a field from its merged world dict alone."""
    world = _load_world()
    if field_id is None or field_id == default_field():
        return world
    sites = {s["id"]: s for s in load_sites().get("sites", [])}
    if field_id not in sites:
        raise ValueError(f"unknown field {field_id!r} (shared/sites.json has {', '.join(sites)})")
    s = sites[field_id]
    w = _deep_merge(world, s.get("world", {}))
    w["field"] = {"id": field_id, "name": s.get("name", field_id), "name_zh": s.get("name_zh", "")}
    rel = field_dir(field_id).relative_to(ROOT).as_posix()
    w.setdefault("map", {})["files"] = {
        "height": f"{rel}/terrain_height.f32",
        "landcover": f"{rel}/terrain_landcover.u8",
        "meta": f"{rel}/terrain_meta.json",
    }
    return w


def _site_airports(field_id: str) -> list:
    """sites.json "airports" of a field (departure runways of the jet-ferry flights), [] if none."""
    for s in load_sites().get("sites", []):
        if s.get("id") == field_id:
            return list(s.get("airports", []))
    return []


def _world_key(world: dict) -> str:
    return hashlib.sha1(json.dumps(world, sort_keys=True).encode("utf-8")).hexdigest()[:16]


# ---------------------------------------------------------------- manifest
def _read_manifest(data: Path):
    m = data / "assets.json"
    if not m.exists():
        return None
    try:
        return json.loads(m.read_text(encoding="utf-8"))
    except Exception:
        return None


def _manifest_ok(site: str, data: Path = DATA, world_key: str | None = None):
    man = _read_manifest(data)
    if man is None:
        return False
    if man.get("version") != ASSET_VERSION:
        return False
    if world_key is None:
        if man.get("world_mtime") != int(WORLD.stat().st_mtime):
            return False
    elif man.get("world_key") != world_key:
        return False
    if man.get("site", "procedural") != site:
        return False
    for name in man.get("files", {}):
        if not (data / name).exists():
            return False
    return True


# A real-site build that fails for lack of network costs 9-18 s per start when offline (DNS
# failures and retries for ~240 files) and minutes when packets are silently dropped (60 s
# socket timeouts), on every start, for a world the user did not explicitly ask for. So the
# fallback is written into the manifest with a timestamp and trusted for FALLBACK_RETRY_S: an
# offline machine starts at once, a machine that is back online gets the real terrain within a
# few hours without anyone doing anything, and --force / an explicit site retries immediately.
# Missing Python packages are not remembered: that check is instant, and the user who just
# installed them expects the next start to use them.
def _fallback_recent(data: Path, world_key: str | None) -> bool:
    man = _read_manifest(data)
    fb = (man or {}).get("fallback") or {}
    if fb.get("from") != "real":
        return False
    if time.time() - float(fb.get("at", 0)) > FALLBACK_RETRY_S:
        return False
    return _manifest_ok("procedural", data, world_key)


def _remember_fallback(data: Path, reason: str):
    man = _read_manifest(data)
    if man is None:
        return
    man["fallback"] = {"from": "real", "at": time.time(), "reason": reason[:300]}
    (data / "assets.json").write_text(json.dumps(man, indent=1), encoding="utf-8")


def _copy_shared():
    """The web client reads the shared JSON definitions from web/data/ (sites.json: the landing
    sites the flight-sim dialog offers and their departure places)."""
    DATA.mkdir(parents=True, exist_ok=True)
    for name in ("world.json", "orbiter_geometry.json", "sites.json"):
        src = ROOT / "shared" / name
        if src.exists():
            dst = DATA / name
            data = src.read_bytes()
            if not dst.exists() or dst.read_bytes() != data:
                dst.write_bytes(data)


def ensure_assets(force: bool = False, log=print, site: str | None = None,
                  field: str | None = None) -> Path:
    """Generate the assets if missing/outdated. Returns the data directory.

    site=None uses world.json "site"; if that is the real site and it cannot be built (no network
    on the first run, decoding packages missing) the procedural world is used instead, with a
    message saying why, so the server still starts. An explicit site raises instead.

    field=None (or the default field) builds world.json into web/data/; another field id from
    shared/sites.json builds that site into web/data/sites/<id>/. A non-default field never falls
    back to the procedural world (its runway elevation and position only make sense on the real
    terrain), so a failure raises."""
    _copy_shared()
    is_default = field is None or field == default_field()
    world = site_world(None if is_default else field)
    # the site's departure airports (jet-ferry flights) are flattened too: they ride along with the world
    # given to the generators and, for a non-default field, in its world key (a changed list rebuilds)
    aps = _site_airports(field or default_field())
    if aps:
        world = dict(world, airports=aps)
    data = field_dir(None if is_default else field)
    wkey = None if is_default else _world_key(world)
    want = site or world.get("site", "procedural")
    if want not in ("real", "procedural"):
        raise ValueError(f"unknown site {want!r} (expected 'real' or 'procedural')")
    if not force and _manifest_ok(want, data, wkey):
        return data
    if not force and site is None and want == "real" and _fallback_recent(data, wkey):
        log("[worldgen] the real-terrain world failed to build recently; using the procedural "
            f"world (retried after {FALLBACK_RETRY_S // 3600} h, or now with --force / --site real)")
        return data
    from . import clouds, terrain

    data.mkdir(parents=True, exist_ok=True)
    if not is_default:
        # .gitignore only names the generated files directly in web/data/; keep the per-field
        # build output (tens of MB each) out of git status without touching the repo's ignores
        ign = DATA / "sites" / ".gitignore"
        if not ign.exists():
            ign.write_text("# generated by worldgen/build.py\n*\n", encoding="utf-8")
    t0 = time.time()
    built = want
    fallback = None
    if want == "real":
        from . import fetch, realsite
        log("[worldgen] building the real-terrain world ...")
        try:
            h, lc, meta, ground = realsite.generate(world, log=log)
        except (realsite.MissingDependency, fetch.FetchError) as e:
            if site is not None or not is_default:
                raise
            log(f"[worldgen] WARNING: cannot build the real-terrain world: {e}")
            log("[worldgen]   fix: pip install -r requirements-worldgen.txt, and network access for the "
                "first build (about 95 MB, cached in .cache/worldgen/); using the procedural world for now")
            built = "procedural"
            # a damaged cache file has just been deleted and is worth re-fetching at once
            if isinstance(e, fetch.FetchError) and not isinstance(e, fetch.CorruptCache):
                fallback = str(e)
            if not force and _manifest_ok(built, data, wkey):
                if fallback:
                    _remember_fallback(data, fallback)
                return data
    if built == "procedural":
        log("[worldgen] generating terrain ...")
        h, lc, meta = terrain.generate(world, log=log)
        ground = None
    (data / "terrain_height.f32").write_bytes(np.ascontiguousarray(h, dtype="<f4").tobytes())
    (data / "terrain_landcover.u8").write_bytes(np.ascontiguousarray(lc).tobytes())
    if built == "real":
        # satellite imagery built earlier (--imagery) for this site stays in use across terrain rebuilds
        from . import imagery
        meta = imagery.attach(data, world, meta)
    (data / "terrain_meta.json").write_text(json.dumps(meta), encoding="utf-8")
    log("[worldgen] generating the cloud weather map ...")
    weather = clouds.weather_map(512)
    (data / "cloud_weather.u8").write_bytes(np.ascontiguousarray(weather).tobytes())
    man = {
        "version": ASSET_VERSION,
        "world_mtime": int(WORLD.stat().st_mtime),
        "site": built,
        "files": {
            "terrain_height.f32": {"type": "f32", "size": [meta["size"], meta["size"]]},
            "terrain_landcover.u8": {"type": "rgba8", "size": [meta["size"], meta["size"]]},
            "terrain_meta.json": {"type": "json"},
            "cloud_weather.u8": {"type": "rgba8", "size": [512, 512]},
        },
        "build_seconds": round(time.time() - t0, 1),
    }
    if ground is not None:
        # desert ground layer (realsite.py), written only for sites whose world asks for one
        (data / "terrain_ground.u8").write_bytes(np.ascontiguousarray(ground).tobytes())
        man["files"]["terrain_ground.u8"] = {"type": "rg8", "size": [meta["size"], meta["size"]]}
    if not is_default:
        (data / "world.json").write_text(json.dumps(world, indent=1, ensure_ascii=False),
                                         encoding="utf-8")
        man["field"] = field
        man["world_key"] = wkey
        man["files"]["world.json"] = {"type": "json"}
    if fallback:
        man["fallback"] = {"from": "real", "at": time.time(), "reason": fallback[:300]}
    (data / "assets.json").write_text(json.dumps(man, indent=1), encoding="utf-8")
    log(f"[worldgen] done in {time.time()-t0:.1f}s -> {data}")
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--site", choices=["real", "procedural"], default=None,
                    help='terrain source (default: shared/world.json "site")')
    ap.add_argument("--field", default=None,
                    help="landing site id from shared/sites.json (default: the world.json site, "
                         "built into web/data/; others go to web/data/sites/<id>/)")
    ap.add_argument("--imagery", action="store_true",
                    help="also build the satellite ground imagery of the field (worldgen/imagery.py; real sites "
                         "only, ~100-250 MB of downloads per site cached in .cache/worldgen/s2rgbnir/, ~10-20 MB "
                         "of files); without it the ground is shaded from the land cover as before")
    a = ap.parse_args()
    data = ensure_assets(force=a.force, site=a.site, field=a.field)
    if a.imagery:
        from . import imagery
        is_default = a.field is None or a.field == default_field()
        man = _read_manifest(data) or {}
        if man.get("site") != "real":
            raise SystemExit("--imagery needs the real-terrain world (this field is built procedural)")
        imagery.build(site_world(None if is_default else a.field), data, force=a.force)
