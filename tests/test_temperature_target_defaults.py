"""The optical temperature default belongs to BME PD, not the retired RTD."""

from contextlib import nullcontext
from unittest import TestCase
from unittest.mock import Mock, patch

from zpnet.shared import temperature_monitor
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
from zpnet.shared.temperature_monitor import TemperatureTarget


class TemperatureTargetDefaultsTest(TestCase):
    def test_pd_default_on_startup_without_saved_settings(self):
        conn = Mock()
        conn.execute.return_value.fetchall.return_value = []
        expected = {"target_c": 29.0, "tolerance_c": 0.5}

        with patch.object(temperature_monitor, "open_db", return_value=nullcontext(conn)):
            for _ in range(2):
                target = TemperatureTarget("PHOTONS")
                self.assertEqual(target.settings(), expected)
                self.assertEqual(target.load(), expected)
                self.assertEqual(target.configure({}), expected)

        self.assertEqual(OPTICAL_TEMPERATURE_SOURCE, "PI.I2C1.BME280.0x77")
        for call in conn.execute.call_args_list:
            self.assertEqual(call.args[1], ("PHOTONS_PD_TEMPERATURE_TARGET",))
            self.assertTrue(call.args[0].startswith("SELECT"))

    def test_saved_pd_target_takes_precedence_on_restart(self):
        conn = Mock()
        saved = {"target_c": 32.0, "tolerance_c": 0.25}
        conn.execute.return_value.fetchall.return_value = [{"payload": saved}]

        with patch.object(temperature_monitor, "open_db", return_value=nullcontext(conn)):
            self.assertEqual(TemperatureTarget("PHOTONS").load(), saved)

    def test_clocks_default_is_unchanged(self):
        self.assertEqual(TemperatureTarget("CLOCKS").settings(),
                         {"target_c": 30.0, "tolerance_c": 0.1})
