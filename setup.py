#!/usr/bin/env python3
"""
Sets up the simulator. Run this once after downloading it, and again after updating it.

It:
1. creates a Python environment for the simulator in the venv folder,
2. installs the packages in requirements.txt, and april_vision, into it,
3. checks they work,
4. tells Webots to run the robot's code with that Python (controllers/psc_robot/runtime.ini).

Your other Python projects aren't affected.

It needs Python 3.10 to 3.14 (3.14 or 3.13 is best). If you start it with another
version, it finds a supported one on this computer and uses that instead. Double-click it
on Windows, or in a terminal in this folder run
    python3 setup.py           (macOS and Linux)
    py setup.py                (Windows)
"""
from __future__ import annotations

import os
import platform
import shutil
import subprocess
import sys
import traceback
import venv
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV = ROOT / "venv"
REQUIREMENTS = ROOT / "requirements.txt"
RUNTIME_INI = ROOT / "controllers" / "psc_robot" / "runtime.ini"

RED, GREEN, RESET = "\x1b[31;1m", "\x1b[32m", "\x1b[0m"

# The Python versions the robot's packages support, newest first.
SUPPORTED = [(3, 14), (3, 13), (3, 12), (3, 11), (3, 10)]
SUPPORTED_TEXT = "3.10 to 3.14"
DOWNLOAD = "https://www.python.org/downloads/latest/python3.14/"

# april_vision finds the markers. It's installed without its dependencies: on Windows they
# include winrt packages, which it only uses to list real USB cameras (the simulator's
# camera is Webots'), and which have no versions for Python 3.14. Its other dependencies
# are in requirements.txt.
APRIL_VISION = "april_vision==3.0.0"


def venv_python() -> Path:
    if platform.system() == "Windows":
        return VENV / "Scripts" / "python.exe"
    return VENV / "bin" / "python"


def find_supported_python() -> str | None:
    """Find a supported Python on this computer, newest first, or None if there isn't one."""
    candidates: list[list[str]] = []
    for major, minor in SUPPORTED:
        if platform.system() == "Windows":
            candidates.append(["py", f"-{major}.{minor}"])
        found = shutil.which(f"python{major}.{minor}")
        if found:
            candidates.append([found])
    for name in ("python3", "python"):
        found = shutil.which(name)
        if found:
            candidates.append([found])
    for command in candidates:
        try:
            out = subprocess.run(
                command + ["-c", "import sys; print(sys.version_info[:2] in "
                                 f"{SUPPORTED}); print(sys.executable)"],
                capture_output=True, text=True, timeout=30)
        except (OSError, subprocess.SubprocessError):
            continue
        lines = out.stdout.splitlines()  # not split(): the path can have spaces in it
        if out.returncode == 0 and len(lines) >= 2 and lines[0] == "True":
            return lines[1].strip()
    return None


def pause() -> None:
    try:
        if sys.stdin.isatty():
            input("Press Enter to close.")
    except EOFError:  # Nobody to press it: Windows counts an empty input as a keyboard
        print()


def run(*args: str) -> None:
    subprocess.check_call([str(a) for a in args], cwd=ROOT)


def write_runtime_ini(python: Path) -> None:
    """Point Webots at the simulator's Python, keeping any other settings in the file."""
    kept: list[str] = []
    in_python = False
    if RUNTIME_INI.exists():
        for line in RUNTIME_INI.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.strip() == "[python]":
                in_python = True
            elif in_python and line.strip().startswith("["):
                in_python = False
                kept.append(line)
            elif not in_python:
                kept.append(line)
    while kept and not kept[-1].strip():
        kept.pop()
    if kept:
        kept.append("")
    kept += ["[python]", f"COMMAND = {python}", ""]
    # Webots reads this file as UTF-8, whatever the computer's own encoding is
    RUNTIME_INI.write_text("\n".join(kept), encoding="utf-8")


def main() -> None:
    sys.stdout.reconfigure(line_buffering=True)  # keep our messages in order with pip's
    if platform.system() == "Windows":
        os.system("")  # lets the Windows console show the coloured messages
    print(f"Python {platform.python_version()} on {platform.platform()}")

    print(f"\nCreating the simulator's Python environment in {VENV}")
    # Link to the Python rather than copying it, as `python -m venv` does: a copy can't
    # find its library with some builds of Python on macOS and Linux.
    venv.create(VENV, with_pip=True, clear=True, symlinks=platform.system() != "Windows")
    python = venv_python()

    print("\nInstalling the packages it needs (this can take a few minutes)")
    run(python, "-m", "pip", "install", "--upgrade", "pip")
    run(python, "-m", "pip", "install", "--only-binary=:all:", "-r", REQUIREMENTS)
    run(python, "-m", "pip", "install", "--only-binary=:all:", "--no-deps", APRIL_VISION)

    print("\nChecking they work")
    run(python, "-c", "import cv2, numpy, april_vision")

    print(f"\nTelling Webots to use this Python ({RUNTIME_INI.relative_to(ROOT)})")
    write_runtime_ini(python)

    print(f"\n{GREEN}Setup complete. Open worlds/hungry_hippos.wbt in Webots to start.{RESET}")


if __name__ == "__main__":
    if sys.version_info[:2] not in SUPPORTED:
        # Started with another Python, for example by double-clicking when a newer one is
        # installed too: run setup again with a supported Python if there's one.
        if platform.system() == "Windows":
            os.system("")
        print(f"This is Python {platform.python_version()}, but the simulator needs "
              f"Python {SUPPORTED_TEXT}.")
        supported = find_supported_python()
        if supported is None:
            print(f"\n{RED}No supported Python is installed. Install Python 3.14 from "
                  f"{DOWNLOAD} then run setup.py again.{RESET}")
            pause()
            sys.exit(1)
        print(f"Running setup with {supported} instead\n", flush=True)
        sys.exit(subprocess.call([supported, str(Path(__file__).resolve())]))
    try:
        main()
    except PermissionError as error:
        # Windows won't replace the environment while Webots is running the robot with it
        print(f"\n{RED}Setup can't change {error.filename}. Close Webots, then run setup.py "
              f"again.{RESET}")
        pause()
        sys.exit(1)
    except Exception:
        traceback.print_exc()
        print(f"\n{RED}Setup failed: see the error above.{RESET}")
        pause()
        sys.exit(1)
    pause()
