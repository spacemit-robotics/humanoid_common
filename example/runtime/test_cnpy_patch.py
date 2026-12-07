#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Configure FindCnpy inside an unrelated Git repository using the pinned offline cache."""

import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    source = Path(sys.argv[1])
    cmake = sys.argv[2]
    module = Path(__file__).resolve().parents[2] / "cmake/FindCnpy.cmake"
    original = (source / "cnpy.cpp").read_bytes()
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        subprocess.run(["git", "init", "-q", str(root)], check=True)
        (root / "CMakeLists.txt").write_text(
            f'cmake_minimum_required(VERSION 3.16)\nproject(probe CXX)\ninclude("{module}")\n')
        env = {**os.environ, "SROBOTIS_THIRDPARTY_CACHE": str(source.parent)}
        build = root / "build"
        for _ in range(2):
            subprocess.run([cmake, "-S", str(root), "-B", str(build), "-DSROBOTIS_THIRDPARTY_FETCH_OFF=ON"],
                           env=env, check=True, timeout=30)
            if (build / "thirdparty/cnpy/cnpy.cpp").read_bytes() == original:
                raise AssertionError("configure succeeded without applying the cnpy patch")
        if (source / "cnpy.cpp").read_bytes() != original:
            raise AssertionError("configure modified the shared cache")


if __name__ == "__main__":
    main()
