"""Shared pytest fixtures for the SITL regression suite: builds
sitl/build/daedalus_sitl(.exe) once per test session via sitl/Makefile.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

SITL_DIR = Path(__file__).resolve().parent.parent


def _make_command() -> str:
    # Prefer plain "make" (Linux CI, most dev machines); fall back to
    # "mingw32-make", which is what MinGW/WinLibs installs on Windows
    # instead of a "make" alias.
    for candidate in ("make", "mingw32-make"):
        if shutil.which(candidate):
            return candidate
    pytest.skip("no 'make' or 'mingw32-make' on PATH — install a C++ toolchain to run the SITL suite")


def _binary_path() -> Path:
    exe_suffix = ".exe" if os.name == "nt" else ""
    return SITL_DIR / "build" / f"daedalus_sitl{exe_suffix}"


@pytest.fixture(scope="session")
def sitl_binary() -> Path:
    """Build (or rebuild, if stale) the SITL binary once per test session."""
    make_cmd = _make_command()
    result = subprocess.run(
        [make_cmd, "-C", str(SITL_DIR), "all"],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, (
        f"SITL build failed:\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    binary = _binary_path()
    assert binary.exists(), f"build reported success but {binary} is missing"
    return binary
