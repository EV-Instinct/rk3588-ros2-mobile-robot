"""Check the actual Karto settings without requiring ROS or PyYAML."""
from decimal import Decimal
from pathlib import Path
import unittest

CONFIG = Path(__file__).resolve().parents[1] / "config/instinct_slam_toolbox.yaml"


def side(width, step):
    cells = Decimal(width) / Decimal(step)
    if cells <= 0 or cells % 2:
        raise ValueError("Expected a positive even number of intervals")
    return int(cells) + 1


class SearchGrid(unittest.TestCase):
    def test_active_search_windows(self):
        values = {}
        for line in CONFIG.read_text(encoding="utf8").splitlines():
            key, _, value = line.partition("#")[0].partition(":")
            if "_search_space_" in key:
                values[key.strip()] = value.strip()
        for kind, expected in [("correlation", 51), ("loop", 161)]:
            prefix = kind + "_search_space_"
            self.assertEqual(side(values[prefix + "dimension"], values[prefix + "resolution"]), expected)

    def test_old_odd_interval_count(self):
        with self.assertRaises(ValueError):
            side("0.45", "0.01")

    def test_old_fractional_interval_count(self):
        with self.assertRaises(ValueError):
            side("8.0", "0.03")
