"""Checks parts of the simulator that don't need Webots: python -m unittest discover tests"""
import ast
import os
import subprocess
import sys
import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import setup  # noqa: E402


def names_in(init_file: Path) -> set:
    """The names in a module's __all__, without importing it."""
    for node in ast.parse(init_file.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "__all__":
            return set(ast.literal_eval(node.value))
    raise AssertionError(f"{init_file} has no __all__")


class SetupTest(unittest.TestCase):
    def test_python_in_a_folder_with_spaces_is_found(self):
        path = r"C:\Users\Jo Smith\Python 314\python.exe"
        result = subprocess.CompletedProcess([], 0, stdout=f"True\n{path}\n", stderr="")
        with mock.patch.object(setup.subprocess, "run", return_value=result):
            self.assertEqual(setup.find_supported_python(), path)

    def test_runtime_ini_is_utf8_and_keeps_other_settings(self):
        with tempfile.TemporaryDirectory() as folder:
            ini = Path(folder) / "runtime.ini"
            ini.write_text("[environment variables]\nA = b\n[python]\nCOMMAND = old\n")
            with mock.patch.object(setup, "RUNTIME_INI", ini):
                setup.write_runtime_ini(Path("/Zoë/python"))
                setup.write_runtime_ini(Path("/Zoë/python"))
            self.assertEqual(
                ini.read_bytes().decode("utf-8").replace(os.linesep, "\n"),
                "[environment variables]\nA = b\n\n[python]\n"
                f"COMMAND = {Path('/Zoë/python')}\n")


class NamesTest(unittest.TestCase):
    @unittest.skipUnless(find_spec("sr.robot3"), "psc-sr-robot3 isn't installed")
    def test_the_simulator_has_every_name_in_the_real_library(self):
        real = names_in(Path(find_spec("sr.robot3").origin))
        simulated = names_in(ROOT / "controllers" / "psc_robot" / "sr" / "robot3" / "__init__.py")
        self.assertEqual(real - simulated, set())


if __name__ == "__main__":
    unittest.main()
