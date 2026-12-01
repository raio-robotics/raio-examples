"""Exercise the original Nav2 recovery code and the stock tree's retry path."""

import sys
from pathlib import Path
import unittest

import yaml

from raio_navigation2.live import BehaviorTree, Event, Recovery, Stage
from raio_navigation2.observation import ObservationCostmap


class Recoveries(unittest.TestCase):
    parameter_file = None

    @classmethod
    def setUpClass(cls):
        root = yaml.safe_load(cls.parameter_file.read_text())
        cls.behavior = root["behavior_server"]["ros__parameters"]
        cls.local = root["local_costmap"]["local_costmap"]["ros__parameters"]

    def setUp(self):
        self.recovery = Recovery(self.behavior, self.local)
        self.addCleanup(self.recovery.close)
        self.costmap = bytes(3600), (60, 60), (-1.5, -1.5)

    def step(self, operation, start, time, pose=(0, 0, 0), occupied=False):
        costs, size, origin = self.costmap
        if occupied:
            costs = bytes([254]) * len(costs)
        return self.recovery.step(
            operation, start, 0.3, 0.15, 10.0, time, pose, (costs, size, origin), 0.05,
        )

    def test_spin_moves_and_finishes(self):
        self.assertEqual(self.step(Stage.SPIN, True, 1)[0], 0)
        self.assertGreater(self.step(Stage.SPIN, False, 1.1)[2][2], 0)
        self.assertEqual(self.step(Stage.SPIN, False, 1.2, (0, 0, 0.35)), (1, 0, (0, 0, 0)))

    def test_wait_finishes_on_simulation_time(self):
        self.assertEqual(self.step(Stage.WAIT, True, 1)[0], 0)
        self.assertEqual(self.step(Stage.WAIT, False, 1.2)[0], 0)
        self.assertEqual(self.step(Stage.WAIT, False, 1.4)[0], 1)

    def test_backup_moves_and_detects_lethal_cells(self):
        self.assertEqual(self.step(Stage.BACK_UP, True, 1)[0], 0)
        self.assertAlmostEqual(self.step(Stage.BACK_UP, False, 1.1)[2][0], -0.15)
        self.assertEqual(self.step(Stage.BACK_UP, False, 1.2, occupied=True),
                         (-1, 714, (0, 0, 0)))

    def test_costmap_clear_uses_same_input_on_next_update(self):
        with ObservationCostmap(True, False, 60, 60, 0.05, 0, 0, composed=True) as local:
            args = (0., 0., 0.), (0., 0., 0.132), [(1., 0., 0.132)]
            before = local.update(*args)
            local.clear()
            after = local.update(*args)
            self.assertEqual(before, after)

    def test_tree_runs_local_clear_before_retrying_controller(self):
        calls = []

        def dispatch(stage, event, *_):
            calls.append((stage, event))
            if stage is Stage.FOLLOW and (Stage.CLEAR_LOCAL, Event.POLL) not in calls:
                return -1, 106
            if stage is Stage.CLEAR_LOCAL and event is Event.START:
                return 0, 0
            return 1, 0

        with BehaviorTree(dispatch) as tree:
            self.assertEqual(tree.tick(1), 0)
            self.assertEqual(tree.tick(1), 1)
        stages = [stage for stage, event in calls if event is Event.START]
        self.assertEqual(stages, [Stage.PLAN, Stage.FOLLOW, Stage.CLEAR_LOCAL, Stage.FOLLOW])


if __name__ == "__main__":
    Recoveries.parameter_file = Path(sys.argv[1])
    unittest.main(argv=[sys.argv[0]], verbosity=2)
