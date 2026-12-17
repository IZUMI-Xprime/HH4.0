"""Load the host-compiled firmware test shared library and run it.

Used when a platform policy blocks executing a freshly built .exe. The C++
test entry point `run_firmware_tests` runs all checks and returns 0 on success.

Exit codes: 0 = all checks passed, 1 = test failure, 2 = library could not be
loaded or the entry point is missing (caller may fall back to the executable).
"""

from __future__ import annotations

import ctypes
import os
import sys
import time
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    argv = argv if argv is not None else sys.argv[1:]
    if not argv:
        print("usage: run_firmware_dll.py <path-to-dll> [mingw-bin-dir]", file=sys.stderr)
        return 2
    dll_path = Path(argv[0]).resolve()
    if not dll_path.is_file():
        print(f"DLL not found: {dll_path}", file=sys.stderr)
        return 2
    if len(argv) > 1:
        bin_dir = str(Path(argv[1]).resolve())
        if hasattr(os, "add_dll_directory") and Path(bin_dir).is_dir():
            os.add_dll_directory(bin_dir)
        os.environ["PATH"] = bin_dir + os.pathsep + os.environ.get("PATH", "")
    # Windows Application Control can block a freshly built DLL while it is
    # being scanned, then allow it a few seconds later. Retry briefly on
    # WinError 4551 before giving up.
    last_exc: Exception | None = None
    for attempt in range(20):
        try:
            lib = ctypes.CDLL(str(dll_path))
            fn = lib.run_firmware_tests
            break
        except (OSError, AttributeError) as exc:
            last_exc = exc
            if isinstance(exc, OSError) and getattr(exc, "winerror", None) == 4551 and attempt < 19:
                time.sleep(2.0)
                continue
            print(f"Could not load/run {dll_path.name}: {exc}", file=sys.stderr)
            return 2
    else:
        print(f"Could not load/run {dll_path.name}: {last_exc}", file=sys.stderr)
        return 2
    fn.restype = ctypes.c_int
    fn.argtypes = []
    return int(fn())


if __name__ == "__main__":
    raise SystemExit(main())
