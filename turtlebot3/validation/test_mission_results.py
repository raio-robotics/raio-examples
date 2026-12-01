"""Check that the launchers cannot report a partial mission as a success."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from turtlebot3_nav.results import ABORTED, SUCCEEDED, verify_mission, write_mission


class MissionResultsTest(unittest.TestCase):
    def test_partial_or_aborted_mission_is_rejected(self):
        goals = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]]
        first = {"goal": goals[0], "status": SUCCEEDED}
        second = {"goal": goals[1], "status": SUCCEEDED}
        with TemporaryDirectory() as directory:
            output = Path(directory) / "mission.json"
            for results in ([first], [first, {**second, "status": ABORTED}]):
                with self.subTest(results=results):
                    write_mission(output, "raio", results)
                    with self.assertRaisesRegex(RuntimeError, "every requested goal"):
                        verify_mission(output, "raio", goals)

            write_mission(output, "raio", [first, second])
            verify_mission(output, "raio", goals)


if __name__ == "__main__":
    unittest.main()
