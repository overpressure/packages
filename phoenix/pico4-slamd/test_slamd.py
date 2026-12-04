# SPDX-License-Identifier: Unlicense
"""pico4-slamd, PICO OS's head tracker's host in its bionic root: the depth mesh's turn to y-up."""

import math
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def read(path: Path) -> str:
    """Return a file's text."""
    return path.read_text(encoding="utf-8")


class DepthMeshTests(unittest.TestCase):
    """PICO OS's see-through depth mesh (libphotoid) in pico4-slamd, fed as its see-through service."""

    def test_head_and_points_go_in_y_up(self):
        # libphotoid takes the head and the map points in libSlam's world turned (-y, x, z): fed
        # unchanged, a head turned right put the hemisphere below the horizon.
        vst = read(ROOT / "vst.c")
        turn = vst[vst.index("\nto_y_up(") :]
        turn = turn[: turn.index("\n}\n")]
        self.assertIn("v[0] = -v[1];\n\tv[1] = x;", turn)
        feed = vst[vst.index("\nvst_feed(") :]
        feed = feed[: feed.index("\n}\n")]
        self.assertIn("to_y_up(position);\n\tto_y_up(orientation + 1);", feed)
        self.assertIn("f->head = head;", feed)
        points = vst[vst.index("\nvst_points(") :]
        points = points[: points.index("\n}\n")]
        self.assertIn("p[0] = -p[1];\n\t\t\tp[1] = x;", points)
        self.assertIn("g_vst.points(&turned);", points)
        # The turn keeps a quaternion's rotation consistent: q' = (w, C v) is C R C^T.
        w, x, y, z = 0.82, -0.56, 0.05, -0.02
        n = math.sqrt(w * w + x * x + y * y + z * z)
        w, x, y, z = w / n, x / n, y / n, z / n

        def rot(w: float, x: float, y: float, z: float) -> list[list[float]]:
            return [
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
            ]

        c = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        r = rot(w, x, y, z)
        c_r_ct = [
            [sum(c[i][a] * r[a][b] * c[j][b] for a in range(3) for b in range(3)) for j in range(3)] for i in range(3)
        ]
        turned = rot(w, -y, x, z)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(turned[i][j], c_r_ct[i][j])


if __name__ == "__main__":
    unittest.main()
