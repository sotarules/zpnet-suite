"""zt ina260_test -v — offline SYSTEM power telemetry checks."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.system import core


class Ina260Test(unittest.TestCase):
    def test_datasheet_example(self):
        # TI INA260 Table 1, supplied in SMBus byte order.
        bus = Mock()
        words = {0x01: 0x1027, 0x02: 0x7025, 0x03: 0x7F3A}
        bus.read_word_data.side_effect = lambda addr, reg: words[reg]
        self.assertEqual(core.read_ina260(1, bus, 0x44),
                         {"amps": 12500.0, "volts": 11.98, "watts": 149.75})

    def test_signed_milliamps(self):
        for raw, ma in ((0, 0), (1, 1.25), (0xFFFF, -1.25), (0xE0C0, -10000)):
            with self.subTest(raw=raw), patch.object(core, "read_word", side_effect=[raw, 0, 0]):
                self.assertEqual(core.read_ina260(2, None, 0x44)["amps"], ma)

    def test_battery_nominal_is_independent_of_measured_voltage(self):
        with (patch.object(core, "open_i2c"),
              patch.object(core, "read_ina260_defensive", return_value={"read_ok": True, "volts": 12.8})):
            power = core.build_power_status()
        battery = power["i2c-1"]["0x44"]
        self.assertEqual(battery["label"], "Battery")
        self.assertEqual(battery["ideal_voltage_v"], 12.0)
        self.assertEqual(battery["volts"], 12.8)
        self.assertEqual(power["i2c-2"]["0x44"]["ideal_voltage_v"], 5.0)


if __name__ == "__main__":
    unittest.main()
