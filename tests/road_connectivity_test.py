"""zt road_connectivity_test -v — local phone, uplink, relay and Wi-Fi recovery."""

from pathlib import Path
import sys
import unittest


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    unittest.main(module=None, argv=[*sys.argv, "tests.test_stats_local",
                                     "tests.test_stats_publication", "tests.test_stats_relay",
                                     "tests.test_choosenet_gateway"])
