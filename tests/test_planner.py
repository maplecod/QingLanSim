"""规划只做一条绕障检查，不跟着参数和跟踪细节改。"""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "demo" / "src" / "planner"))

from planner.cycle import steer
from planner.goal import Goal
from planner.params import configure


class PlanAroundObstacle(unittest.TestCase):
    def test_reaches_the_far_side_of_a_wall(self):
        cost = np.zeros((20, 20), np.int16)
        cost[2:18, 10] = 100
        path, _linear, _angular, status, final = steer(
            cost, 0.0, 0.0, 1.0, (2.5, 10.5, 0.0), Goal(16.5, 10.5, None), configure({}))
        self.assertTrue(final)
        self.assertIn(status, ("track", "turn"))
        self.assertGreater(path[-1][0], 15.0)
        for x, y in path:
            self.assertFalse(abs(x - 10.5) < 0.2 and 2.4 < y < 17.6)


if __name__ == "__main__":
    unittest.main()
