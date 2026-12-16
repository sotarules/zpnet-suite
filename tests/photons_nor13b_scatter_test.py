"""zt photons_nor13b_scatter_test — B-only populations over a running RAW epoch."""
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_lap_scatter_test import restart, row
from zpnet.processes.photons.lap_scatter import LapScatter, WINDOWS
from zpnet.processes.photons.nor12r import B_SCHEMA


def main(_argv):
    acc = LapScatter()
    old = row(536, 5100.)
    old["nor12r"] = dict(schema="PI_PHOTONS_NOR12R_V1", lap_ns=5101., adjustment_ns=1., lap_buckets={})
    old["photons"]["stats"]["lap_buckets"] = {}
    old["lap_scatter"] = acc.ingest(old)
    acc = restart(acc, old)
    counts = {536: 1}

    def cut(i, lap, n=400):
        nonlocal acc
        f = row(i, 5100.)
        f["photons"]["race"]["flight_ns"]["n"] = n
        counts[i] = n
        stats = f["photons"]["stats"]
        raw = stats["lap_buckets"] = {}
        proof = stats["rolling_ppb_checkpoint"] = {}
        for key, span in (*WINDOWS[1:], ("total", i)):
            start = max(0, i - span)
            if start and span > 600:
                start = 1 + 60 * ((start + 58) // 60)
            # Assume 400 races in RAW seconds we didn't receive.
            races = 400 * (i - start) + sum(m - 400 for j, m in counts.items() if j > start)
            raw[key] = dict(sample_count=races, mean_lap_ns=5100.)
            proof[key] = {"anchor": {"sequence": start}}
        f["nor12r"] = dict(schema=B_SCHEMA, lap_ns=lap)
        f["lap_scatter"] = acc.ingest(f)
        b = f["nor12r"]["lap_buckets"] = acc.corrected_buckets(f)
        acc = restart(acc, f)
        return b, f["lap_scatter"]["windows"]

    b, scatter = cut(537, None)  # warmup: no legacy scatter or RAW substitution
    assert all(v is None for v in b.values()) and scatter["24_hour"]["n"] == 0
    cut(538, 5151., 100)
    b, scatter = cut(541, 5153., 300)  # 539 and 540 were missed
    assert b["60_sec"] == dict(sample_count=400, mean_lap_ns=5152.5)
    assert scatter["60_sec"]["n"] == 2 and scatter["60_sec"]["mean_ns"] == 5152.
    cut(542, 5155., 200)
    assert cut(602, None)[0]["60_sec"] is None
    # The requested edge 535 precedes B, but the producer anchor 541 does not.
    b, scatter = cut(4135, None)
    assert b["60_min"] == dict(sample_count=200, mean_lap_ns=5155.)
    assert scatter["60_min"]["n"] == 1 and scatter["60_min"]["start_after_update_count"] == 541
    assert acc.b_mean_between(541, 4136) == 5155.
    assert acc.b_mean_between(601, 4142) is None
    b, scatter = cut(100000, None)
    assert b["24_hour"] is None and b["total"]["sample_count"] == 600
    print("PHOTONS NOR13-B: cutover, gaps, race weighting, minute edges and recovery PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
