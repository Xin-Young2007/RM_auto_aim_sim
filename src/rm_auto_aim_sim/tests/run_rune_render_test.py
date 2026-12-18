#!/usr/bin/env python3
"""Render the Power Rune verification states through the real C++ CameraRenderer.

Makes an EGL GL context current (MuJoCo 3.3.7 bundled EGL), calls RunRuneRenderProbe in
build/rm_auto_aim_sim/libaim_render_probe.so (tests/render_probe.cpp), then converts every
PPM to PNG with /usr/bin/python3 + PIL. The probe writes <outdir>/rune_report.txt with the
snapshot, material visibility map and pixel statistics for every state, and fails on any
mismatch (exit != 0). States (Rust-aligned feedback: no blackout gap, no hit flash,
immediate next group, forgiving wrong/duplicate hits by default): inactive, small
highlight/hit-immediate/duplicate-forgiven/activated, big group1/first-hit(V-frame only)/
secondary-no-flash/group2-immediate/group2-secondary/group3..5/group5-secondary/activated,
big duplicate-forgiven/wrong-forgiven, strict wrong+duplicate failure, red, disabled,
re-enabled, plus neutral-lit free-camera wide views.

Usage (from the repo root, after `bash build.sh`):
  export CONDA_PREFIX=/home/twy/mujoco_env
  export MUJOCO_GL=egl __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
         __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  /home/twy/mujoco_env/bin/python src/rm_auto_aim_sim/tests/run_rune_render_test.py \
      --outdir /tmp/rune_render_out
"""
import argparse
import ctypes
import os
from pathlib import Path
import subprocess
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
for key, value in {
    "__NV_PRIME_RENDER_OFFLOAD": "1",
    "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
    "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
}.items():
    os.environ.setdefault(key, value)

import mujoco  # noqa: E402

parser = argparse.ArgumentParser()
REPO = Path(__file__).resolve().parents[3]
parser.add_argument("--library", default=str(REPO / "build/rm_auto_aim_sim/libaim_render_probe.so"))
parser.add_argument("--config", default=str(REPO / "src/rm_auto_aim_sim/config/sim.yaml"))
parser.add_argument("--outdir", default="/tmp/rune_render_out")
parser.add_argument("--no-convert", action="store_true")
args = parser.parse_args()

outdir = Path(args.outdir)
outdir.mkdir(parents=True, exist_ok=True)
context = mujoco.GLContext(1280, 1024)
context.make_current()
library = ctypes.CDLL(os.path.abspath(args.library))
library.RunRuneRenderProbe.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
library.RunRuneRenderProbe.restype = ctypes.c_int
result = library.RunRuneRenderProbe(os.fsencode(args.config), os.fsencode(str(outdir)))
context.free()
if not args.no_convert:
    ppm = sorted(outdir.glob("*.ppm"))
    if ppm:
        script = (
            "import sys\n"
            "from PIL import Image\n"
            "for p in sys.argv[1:]:\n"
            "    Image.open(p).save(p[:-4] + '.png')\n"
        )
        subprocess.run(["/usr/bin/python3", "-c", script, *map(str, ppm)], check=True)
    print(f"Converted {len(ppm)} PPM files to PNG in {outdir}")
raise SystemExit(result)
