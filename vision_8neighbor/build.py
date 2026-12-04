"""Build the standard-C++17 search kernel; OpenCV C++ SDK is not required."""

import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent
LIBRARY = ROOT / "_native" / "libboundary.so"


def build():
    source = ROOT / "boundary_native.cpp"
    if LIBRARY.exists() and LIBRARY.stat().st_mtime >= source.stat().st_mtime:
        return LIBRARY
    LIBRARY.parent.mkdir(exist_ok=True)
    subprocess.run(
        [
            os.environ.get("CXX", "c++"),
            "-O3",
            "-std=c++17",
            "-fPIC",
            "-shared",
            str(source),
            "-o",
            str(LIBRARY),
        ],
        check=True,
    )
    return LIBRARY


if __name__ == "__main__":
    print(build())
