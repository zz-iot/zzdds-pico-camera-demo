#!/usr/bin/env python3
"""Generate Python zzdds wrapper for idl/camera_frame.idl into viewer/gen_py/."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ZZDDS_OUT = ROOT.parent / "zzdds" / "zig-out"
ZIDL = ZZDDS_OUT / "bin" / "zidl"
PLUGIN = ZZDDS_OUT / "bin" / "zidl-gen-zzdds"
IDL = ROOT / "idl" / "camera_frame.idl"
OUT_DIR = ROOT / "viewer" / "gen_py"


def main() -> int:
    if not ZIDL.is_file() or not PLUGIN.is_file():
        print(
            f"FAIL: expected zidl and zidl-gen-zzdds in {ZIDL.parent}. Build zzdds first with:\n"
            f"  cd {ROOT.parent / 'zzdds'} && zig build -Dpython-binding=true",
            file=sys.stderr,
        )
        return 1
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    cmd = [str(ZIDL), "-b", "python", "--plugin", "zzdds", "-o", str(OUT_DIR), str(IDL)]
    subprocess.run(cmd, check=True)
    print(f"Generated camera_frame.py and camera_frame_zzdds.py in {OUT_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
