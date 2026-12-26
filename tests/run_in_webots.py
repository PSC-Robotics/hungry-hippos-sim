"""
Runs the simulator in Webots and checks that the robot works:

    python tests/run_in_webots.py <webots command> [folder]

It copies the simulator to <folder>, which must not exist yet (default: a temporary folder),
runs setup.py there as a user would, then runs tests/robot_check.py as the robot's code, and
the example robot.py. It fails unless both finish without an error.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TIMEOUT = 150  # seconds, for each run


def stop(process: subprocess.Popen) -> None:
    if sys.platform == "win32":  # Webots starts other processes, which hold the output open
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(process.pid)], capture_output=True)
    else:
        process.terminate()
    try:
        process.wait(15)
    except subprocess.TimeoutExpired:
        process.kill()


def run(webots: str, folder: Path, port: int, expected: str, world: str = "hungry_hippos") -> bool:
    """Run a world until the robot's code finishes. True if it printed the expected line."""
    command = [webots, "--batch", "--mode=fast", "--minimize", "--stdout", "--stderr",
               f"--port={port}", str(folder / "worlds" / f"{world}.wbt")]
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, encoding="utf-8", errors="replace")
    lines: list[str] = []

    def read() -> None:
        assert process.stdout is not None
        for line in process.stdout:
            print("   ", line.rstrip(), flush=True)
            lines.append(line)

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    ends = ("Your code has finished", "exited with status", "terminated", "was not found")
    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline and process.poll() is None:
        if any(end in line for line in list(lines) for end in ends):
            time.sleep(1)  # for the last of the output
            break
        time.sleep(0.2)
    else:
        print("Webots closed" if process.poll() is not None else "Timed out", flush=True)
    stop(process)
    reader.join(5)
    text = "".join(lines)
    errors = [line for line in lines if line.startswith("ERROR")]
    return (expected in text and "Your code has finished" in text and "crashed" not in text
            and not errors)


def main() -> int:
    webots = sys.argv[1]
    if sys.platform == "win32":  # Windows' temporary folder has the user's name in its path
        temp = Path(tempfile.gettempdir()) / "Zoë test"
        temp.mkdir(exist_ok=True)
        os.environ["TEMP"] = os.environ["TMP"] = tempfile.tempdir = str(temp)
    folder = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(tempfile.mkdtemp()) / "simulator"
    print(f"Copying the simulator to {folder}", flush=True)
    shutil.copytree(ROOT, folder, ignore=shutil.ignore_patterns(".git", "venv", "usb",
                                                                "runtime.ini", "__pycache__"))
    subprocess.run([sys.executable, str(folder / "setup.py")], check=True,
                   stdin=subprocess.DEVNULL)
    robot_code = folder / "controllers" / "psc_robot" / "robot.py"
    example = robot_code.read_bytes()
    results = {}
    for number, (name, code, expected) in enumerate((
            ("every part of the robot", (ROOT / "tests" / "robot_check.py").read_bytes(),
             "ALL CHECKS PASSED"),
            ("the example robot.py", example, "Now write your own code here"))):
        print(f"\nRunning {name}", flush=True)
        robot_code.write_bytes(code)
        results[name] = run(webots, folder, 1260 + number, expected)
    print()
    for name, passed in results.items():
        print("PASS" if passed else "FAIL", name)
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
