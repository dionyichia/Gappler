"""L0: every script a nav CMakeLists installs with install(PROGRAMS ...) is executable (T0.25g).

build.sh uses --symlink-install, so the installed file is a link to the source file. A source file without the
executable bit makes `ros2 run` and a launch Node() fail with "No executable found". Stdlib only, runs nothing."""
import os
from pathlib import Path
import re
import unittest

REPO = Path(__file__).resolve().parents[1]


class InstalledScriptsTests(unittest.TestCase):
    def test_programs_are_executable(self):
        checked = 0
        for cmake in REPO.glob("nav/*/CMakeLists.txt"):
            for block in re.findall(r"install\(\s*PROGRAMS(.*?)DESTINATION", cmake.read_text(), re.S):
                for name in block.split():
                    path = cmake.parent / name
                    with self.subTest(script=str(path.relative_to(REPO))):
                        self.assertTrue(os.access(path, os.X_OK), "not executable: chmod +x it and commit the mode")
                    checked += 1
        self.assertGreater(checked, 0, "found no install(PROGRAMS ...) at all: the pattern no longer matches")


if __name__ == "__main__":
    unittest.main()
