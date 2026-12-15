"""Exercise paired source edits in disposable Pi and Teensy files."""
from importlib.util import cache_from_source
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tests.photons_nor_h_select import SETTINGS, select


class TestSelection(unittest.TestCase):
    def sources(self, seconds, q355, h10t):
        return {
            name: newline.join((
                "unchanged", prefix + str(seconds),
                prefix.replace("NOR_H_SECONDS", "USE_Q355") + str(q355),
                prefix.replace("NOR_H_SECONDS", "USE_H10T") + str(h10t), "",
            )).encode()
            for (name, prefix), newline in zip(SETTINGS.items(), ("\r\n", "\n"))
        }

    def setUp(self):
        checkout = TemporaryDirectory()
        self.addCleanup(checkout.cleanup)
        self.root = Path(checkout.name)
        for name, data in self.sources(10, 1, 0).items():
            path = self.root / name
            path.parent.mkdir(parents=True)
            path.write_bytes(data)

    def snapshot(self):
        return {name: (self.root / name).read_bytes() for name in SETTINGS}

    def test_switch_and_revert(self):
        for n, q, t in ((10, 0, 1), (10, 0, 1), (10, 1, 0), (10, 0, 1),
                        (10, 0, 0), (5, 0, 0), (0, 0, 0)):
            select(self.root, n, q355=bool(q), h10t=bool(t))
            self.assertEqual(self.snapshot(), self.sources(n, q, t))

    def test_bad_combinations_do_not_edit(self):
        before = self.snapshot()
        for args in ((10, True, True), (15, False, True), (5, True, False)):
            with self.assertRaises(ValueError):
                select(self.root, *args)
            self.assertEqual(self.snapshot(), before)

    def test_switch_invalidates_same_size_bytecode(self):
        path = self.root / "zpnet/processes/photons/core.py"
        cache = Path(cache_from_source(str(path)))
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_bytes(b"old model")
        select(self.root, 10, h10t=True)
        self.assertFalse(cache.exists())

    def test_missing_pi_flag_leaves_teensy_untouched(self):
        path = self.root / "zpnet/processes/photons/core.py"
        path.write_bytes(path.read_bytes().replace(b"PHOTONS_USE_H10T = 0", b""))
        before = self.snapshot()
        with self.assertRaisesRegex(ValueError, "H10T"):
            select(self.root, 10, h10t=True)
        self.assertEqual(self.snapshot(), before)
