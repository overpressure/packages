# SPDX-License-Identifier: Unlicense
"""shm-clean: what ended processes left in /dev/shm goes, nothing a process still uses."""

import importlib.machinery
import importlib.util
import os
import tempfile
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
PATH = HERE / "shm-clean"
_loader = importlib.machinery.SourceFileLoader("shm_clean", str(PATH))
_spec = importlib.util.spec_from_loader("shm_clean", _loader)
assert _spec is not None
tool = importlib.util.module_from_spec(_spec)
_loader.exec_module(tool)


class CleanTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.shm = Path(self.dir.name) / "shm"
        self.proc = Path(self.dir.name) / "proc"
        self.shm.mkdir()
        self.proc.mkdir()
        self.uid = os.getuid()
        old = time.time() - 600
        for name in ("Shm_left", "Shm_mapped", "Shm_open", "Shm_new"):
            f = self.shm / f"u{self.uid}-{name}"
            f.write_bytes(b"x")
            if name != "Shm_new":
                os.utime(f, (old, old))
        (self.shm / f"u{self.uid}-ValveIPCSharedObj-Steam").write_bytes(b"x")
        (self.shm / "fex-4242-stats").write_bytes(b"x")
        (self.shm / "fex-100-stats").write_bytes(b"x")
        self.process("100", "steam", maps=f"7f00-7f10 rw-s 0 00:1a 5 {self.shm}/u{self.uid}-Shm_mapped\n")
        self.process("101", "steamwebhelper", fd=f"{self.shm}/u{self.uid}-Shm_open")

    def tearDown(self):
        self.dir.cleanup()

    def process(self, pid: str, comm: str, maps: str = "", fd: str = "") -> None:
        p = self.proc / pid
        (p / "fd").mkdir(parents=True)
        (p / "comm").write_text(comm + "\n")
        (p / "maps").write_text(maps)
        if fd:
            (p / "fd" / "3").symlink_to(fd)

    def left(self) -> set[str]:
        return {f.name for f in self.shm.iterdir()}

    def test_only_what_ended_processes_left_goes(self):
        tool.main(["shm-clean", str(self.shm), str(self.proc)])
        u = f"u{self.uid}-"
        self.assertEqual(
            self.left(),
            {u + "Shm_mapped", u + "Shm_open", u + "Shm_new", u + "ValveIPCSharedObj-Steam", "fex-100-stats"},
        )

    def test_nothing_goes_while_a_compositor_runs(self):
        self.process("102", "vrcompositor")
        before = self.left()
        tool.main(["shm-clean", str(self.shm), str(self.proc)])
        self.assertEqual(self.left(), before)


if __name__ == "__main__":
    unittest.main()
