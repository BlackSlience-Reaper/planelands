"""Cached downloads of the public, no-account data sets the real-site world is built from.

Everything lands under <repo>/.cache/worldgen/ (git-ignored) and is never fetched twice:
a file is written to <name>.part first and renamed only once it is complete, so an
interrupted run leaves no truncated file that a later run would trust.
Only the data URL is requested; the client identifies itself with a generic name.
Proxies come from the usual HTTPS_PROXY / HTTP_PROXY environment variables (urllib).
"""
from __future__ import annotations

import http.client
import os
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CACHE = ROOT / ".cache" / "worldgen"
USER_AGENT = "planelands-worldgen/1.0"


class FetchError(RuntimeError):
    pass


class CorruptCache(FetchError):
    """A cached file that does not decode; it has been deleted and the next build fetches it."""


def cached(rel: str) -> Path:
    return CACHE / rel


def fetch(url: str, rel: str, missing_ok: bool = False, retries: int = 3) -> Path | None:
    """Download url to CACHE/rel unless it is already there. Returns the path, or None for a
    404 when missing_ok (terrain tiles over open ocean can be absent)."""
    dest = cached(rel)
    if dest.exists():
        return dest
    miss = dest.with_name(dest.name + ".404")
    if missing_ok and miss.exists():
        return None
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(dest.name + ".part")
    err = None
    for attempt in range(retries):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=60) as r, open(part, "wb") as f:
                expect = r.headers.get("Content-Length")
                got = 0
                while True:
                    chunk = r.read(1 << 20)
                    if not chunk:
                        break
                    f.write(chunk)
                    got += len(chunk)
            # A dropped connection can end the body early without any exception (urllib just
            # returns b""), and once renamed the truncated file would be trusted forever. The
            # length check is only possible when the server sends Content-Length (S3 always does;
            # a chunked or compressed response would not, and is then taken as is).
            if expect is not None and expect.strip().isdigit() and got != int(expect):
                raise OSError(f"short read: {got} of {int(expect)} bytes")
            os.replace(part, dest)
            return dest
        except urllib.error.HTTPError as e:
            if e.code in (403, 404) and missing_ok:
                miss.write_bytes(b"")
                return None
            err = e
        except (urllib.error.URLError, OSError, TimeoutError, http.client.HTTPException) as e:
            err = e
        time.sleep(1.5 * (attempt + 1))
    try:
        part.unlink()
    except OSError:
        pass
    raise FetchError(f"download failed: {url}: {err!r}")


def fetch_many(jobs, workers: int = 8, missing_ok: bool = False, log=print):
    """jobs: list of (url, rel). Returns {rel: path or None}. Downloads in parallel; reports
    how much was actually transferred (cached files cost nothing)."""
    todo = [(u, r) for u, r in jobs if not cached(r).exists()
            and not (missing_ok and cached(r).with_name(cached(r).name + ".404").exists())]
    if todo:
        log(f"    downloading {len(todo)} of {len(jobs)} files ...")
    with ThreadPoolExecutor(max_workers=workers) as ex:
        paths = list(ex.map(lambda j: fetch(j[0], j[1], missing_ok=missing_ok), jobs))
    if todo:
        nbytes = sum(cached(r).stat().st_size for _, r in todo if cached(r).exists())
        log(f"    downloaded {nbytes / 1e6:.1f} MB")
    return {r: p for (_, r), p in zip(jobs, paths)}


def fetch_range(url: str, start: int, length: int, rel: str, retries: int = 3) -> Path | None:
    """Download bytes [start, start + length) of url to CACHE/rel unless already there (HTTP Range;
    cloud-optimised GeoTIFFs are read a few internal tiles at a time instead of as 600 MB files).
    None for a missing file (404 / 403: no tile there). Same .part / length rules as fetch()."""
    dest = cached(rel)
    if dest.exists():
        return dest
    miss = dest.with_name(dest.name + ".404")
    if miss.exists():
        return None
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(dest.name + ".part")
    err = None
    for attempt in range(retries):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT,
                                                       "Range": f"bytes={start}-{start + length - 1}"})
            with urllib.request.urlopen(req, timeout=60) as r:
                data = r.read()
            # a server that ignores Range answers 200 with the whole file: never cache that as the window
            if len(data) != length:
                raise OSError(f"range read returned {len(data)} of {length} bytes")
            part.write_bytes(data)
            os.replace(part, dest)
            return dest
        except urllib.error.HTTPError as e:
            if e.code in (403, 404):
                miss.parent.mkdir(parents=True, exist_ok=True)
                miss.write_bytes(b"")
                return None
            err = e
        except (urllib.error.URLError, OSError, TimeoutError, http.client.HTTPException) as e:
            err = e
        time.sleep(1.5 * (attempt + 1))
    try:
        part.unlink()
    except OSError:
        pass
    raise FetchError(f"download failed: {url} [{start}+{length}]: {err!r}")
