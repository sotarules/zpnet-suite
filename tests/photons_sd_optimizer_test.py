"""Host-only SD search tests; no hardware or database.

Run with: zt photons_sd_optimizer_test
"""
import sys
from zpnet.processes.photons.sd_optimizer import SDOptimizer


class Rig:
    def __init__(self, start=1800):
        self.search = SDOptimizer(1850, 1000)
        self.code = start
        self.now = self.seq = 0
        self.moves = []
        self.search.start(start, self.now)

    def tick(self, *, n=850, temp=28.0, hold=None, repeat=False):
        self.now += 1
        if not repeat:
            self.seq += 1
        # Synthetic local minimum at 1780 mV, with actual spread in seconds.
        noise = 0.02 + abs(self.code - 1780) * 0.002
        f = {"received_monotonic": self.now, "reset_count": 0,
             "sequence": self.seq, "acquisition_signature": {"id": 1},
             "snapshot_ok": True, "fragment_period_ns": 1_000_000_000,
             "fragment_elapsed_ms": 1000, "temperatures_c": {"rtd": temp},
             "dac_witness": {"state": "CONFIGURED", "commanded_code": self.code},
             "raw_flight_ns": {"n": n, "mean": 5150 + noise * (-1 if self.seq % 2 else 1)},
             "attempts": 850}
        next_code = self.search.observe(f, hold, self.now)
        if next_code is not None:
            self.moves.append(next_code)
            self.code = next_code
        return next_code

    def finish(self, reject_code=None):
        for _ in range(1500):
            self.tick(n=100 if self.code == reject_code else 850)
            if self.search.phase in ("COMPLETE", "INTERRUPTED"):
                break
        assert self.search.phase == "COMPLETE", self.search.brief()


def main(_argv):
    rig = Rig()
    for _ in range(6):
        assert rig.tick() is None
    assert not rig.search.samples
    rig.tick()
    assert len(rig.search.samples) == 1
    rig.tick(repeat=True)
    assert len(rig.search.samples) == 1
    rig.finish()
    assert rig.code == 1780, rig.search.brief()
    assert all(1700 <= c <= 1850 for c in rig.moves)
    assert all(t["seconds"] == 60 for t in rig.search.trials)
    assert len(rig.search.trials) <= 15
    assert rig.search.best["sd_ps"] < 21
    before = len(rig.moves)
    rig.tick()
    assert len(rig.moves) == before

    rig = Rig(1850)
    rig.finish()
    assert all(c <= 1850 for c in rig.moves)
    assert rig.code == 1780

    rig = Rig()
    rig.finish(reject_code=1790)
    assert any(t["status"] == "LOW_POPULATION" for t in rig.search.trials)
    assert rig.code != 1790
    assert rig.search.best["accepted"] >= 0.95 * rig.search.best["attempts"]

    rig = Rig()
    for _ in range(7):
        rig.tick(n=100)
    assert rig.search.reason == "INITIAL_POPULATION_TOO_LOW" and not rig.moves

    rig = Rig()
    rig.tick(hold="MAINTENANCE")
    assert rig.search.reason == "MAINTENANCE" and not rig.moves

    rig = Rig()
    for _ in range(7):
        rig.tick()
    rig.tick(temp=28.3)
    assert rig.search.reason == "TEMPERATURE_DRIFT" and not rig.moves

    rig = Rig()
    rig.tick()
    rig.seq += 1
    rig.tick()
    assert rig.search.reason == "FEEDBACK_DISCONTINUITY" and not rig.moves

    print("PHOTONS SD OPTIMIZER: convergence, rail, population, settling, duplicate, holds, thermal drift and gaps PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
