#!/usr/bin/env python3
"""Generate Python zzdds wrapper for idl/camera_frame.idl into viewer/gen_py/."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ZZDDS_OUT = ROOT.parent / "zzdds" / "zig-out"
ZIDL = ZZDDS_OUT / "bin" / "zidl"
IDL = ROOT / "idl" / "camera_frame.idl"
OUT_DIR = ROOT / "viewer" / "gen_py"


def main() -> int:
    if not ZIDL.exists():
        print(
            f"FAIL: {ZIDL} not found. Build zzdds first with:\n"
            f"  cd {ROOT.parent / 'zzdds'} && zig build -Dpython-binding=true",
            file=sys.stderr,
        )
        return 1
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    cmd = [str(ZIDL), "-b", "python", "--generate-zzdds-wrappers", "-o", str(OUT_DIR), str(IDL)]
    subprocess.run(cmd, check=True)
    print(f"Generated {OUT_DIR / 'camera_frame.py'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
