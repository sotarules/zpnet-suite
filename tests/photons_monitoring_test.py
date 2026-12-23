"""zt photons_monitoring_test [-v] [--full]"""
from pathlib import Path
import sys
import unittest


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    modules = ["tests.test_photons_monitoring"]
    if "--full" in sys.argv:
        sys.argv.remove("--full")
        modules.extend([
            "tests.test_rtd_poll_timing",
            "tests.test_temperature_target_defaults",
            "tests.test_temperature_monitor_integration",
            "tests.test_photons_high1",
            "tests.test_photons_heater_history",
            "tests.test_stats_publication",
            "tests.test_stats_relay",
        ])
    unittest.main(module=None, argv=[*sys.argv, *modules])
