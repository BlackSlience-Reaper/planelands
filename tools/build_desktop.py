"""Build dist/Planelands/Planelands.exe with PyInstaller.

    uv pip install --python .venv/Scripts/python.exe pyinstaller
    .venv/Scripts/python.exe tools/build_desktop.py
"""
from __future__ import annotations

import os
from pathlib import Path
from tempfile import TemporaryDirectory

from build_web import ensure_generated

ROOT = Path(__file__).resolve().parents[1]


def main():
    import PyInstaller.__main__

    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(name, "1")
    ensure_generated()

    # Ship the simulator sources for trim cache signatures and /py/sim.zip.
    # PyInstaller's built-in SciPy hooks supply its native dependencies.
    with TemporaryDirectory(prefix="planelands-") as work:
        PyInstaller.__main__.run([
            "--noconfirm", "--onedir", "--windowed", "--noupx", "--name", "Planelands",
            "--paths", str(ROOT), "--distpath", str(ROOT / "dist"),
            "--workpath", work, "--specpath", work,
            "--add-data", f"{ROOT / 'web'}:web",
            "--add-data", f"{ROOT / 'shared'}:shared",
            "--add-data", f"{ROOT / 'server.py'}:.",
            "--collect-all", "sim",
            "--collect-all", "cvxpy",
            "--collect-all", "clarabel",
            "--collect-all", "osqp",
            str(ROOT / "desktop.py"),
        ])


if __name__ == "__main__":
    main()
