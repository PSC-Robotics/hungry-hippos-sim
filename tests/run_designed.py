"""
Runs robots made in Robot Designer in Webots, all at once, and checks that their parts work:

    python tests/run_designed.py <webots command> [Python with april_vision]

Without a Python it uses the one setup.py made in the venv folder. It runs:
  - a robot with one of everything (designed/make_robot.py), with designed/robot_check.py
  - the same robot with its Arduino running its own sketch. That needs Node.js. With
    PSC_ARDUINO_RUN set to the real arduino-run.mjs, the sketch really runs; otherwise
    designed/fake-arduino-run.mjs stands in for it
  - robots on mecanum and omni wheels, with the arena's friction (designed/wheels.py)
"""
from __future__ import annotations

import os
import shutil
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent / "designed"))

import setup  # noqa: E402
from make_robot import robot  # noqa: E402
from run_in_webots import ROOT, run  # noqa: E402
from wheels import world  # noqa: E402

DESIGNED = ROOT / "tests" / "designed"


def copy(folder: Path, python: str, code: str, own: bool = False) -> Path:
    """A copy of the simulator with the test robot in it."""
    for name in ("controllers", "protos", "worlds"):
        shutil.copytree(ROOT / name, folder / name, ignore=shutil.ignore_patterns("__pycache__", "runtime.ini"))
    controller = folder / "controllers" / "psc_robot"
    (controller / "runtime.ini").write_text(f"[python]\nCOMMAND = {python}\n", encoding="utf-8")
    (folder / "protos" / "SimpleRobot.proto").write_text(robot(), encoding="utf-8")
    shutil.copy(DESIGNED / code, controller / "robot.py")
    wiring = (DESIGNED / "wiring.py").read_text(encoding="utf-8")
    if own:
        wiring = wiring.replace('"mode": "psc"', '"mode": "own"')
        shutil.copy(DESIGNED / "sketch.hex", controller)
        shutil.copy(DESIGNED / "fake-arduino-run.mjs", controller / "arduino-run.mjs")
    with open(controller / "sim_wiring.py", "a", encoding="utf-8") as out:
        out.write(wiring)
    return folder


def wheels(folder: Path, python: str) -> Path:
    """A world of robots on wheels with rollers."""
    controller = folder / "controllers" / "wheels"
    controller.mkdir(parents=True)
    (folder / "worlds").mkdir()
    shutil.copy(DESIGNED / "wheels.py", controller)
    (controller / "runtime.ini").write_text(f"[python]\nCOMMAND = {python}\n", encoding="utf-8")
    arena = (ROOT / "worlds" / "hungry_hippos.wbt").read_text(encoding="utf-8")
    (folder / "worlds" / "wheels.wbt").write_text(world(arena), encoding="utf-8")
    return folder


def main() -> int:
    webots, python = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else str(setup.venv_python())
    folder = Path(tempfile.mkdtemp())
    jobs = {
        "every part of a designed robot": (copy(folder / "parts", python, "robot_check.py"), "ALL CHECKS PASSED"),
        "wheels with rollers": (wheels(folder / "wheels", python), "WHEELS PASSED", "wheels"),
    }
    if shutil.which("node") or os.environ.get("PSC_ARDUINO_RUN"):
        jobs["an Arduino with its own sketch"] = (
            copy(folder / "own", python, "own_sketch_check.py", own=True), "ALL CHECKS PASSED")
    try:
        with ThreadPoolExecutor() as pool:
            going = {name: pool.submit(run, webots, job[0], 1300 + 12 * i, *job[1:])
                     for i, (name, job) in enumerate(jobs.items())}
            results = {name: job.result() for name, job in going.items()}
    finally:
        shutil.rmtree(folder, ignore_errors=True)
    print()
    for name, passed in results.items():
        print("PASS" if passed else "FAIL", name)
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
