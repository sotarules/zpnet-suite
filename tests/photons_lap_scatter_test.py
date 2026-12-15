"""Host-only rolling LAP statistics tests. Run: zt photons_lap_scatter_test."""
import json
import math
from pathlib import Path
import statistics
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons.lap_scatter import LapScatter, WINDOWS


def row(update, value, *, sequence=None, reset=0, model="NOR11"):
    return {"sequence": update if sequence is None else sequence,
            "photons": {"stats": {"update_count": update, "reset_count": reset,
                                  "acquisition_id": 1},
                        "voltage_normalization": {"model_id": model},
                        "race": {"flight_ns": {"n": int(value is not None), "mean": value}}}}


def close(actual, expected):
    assert math.isclose(actual, expected, rel_tol=1e-8, abs_tol=1e-7), (actual, expected)


def restart(acc, publication):
    image, owner = json.loads(json.dumps([acc.checkpoint(), publication]))
    restored = LapScatter()
    restored.restore(owner, image)
    assert restored.checkpoint() == acc.checkpoint()
    return restored


def test_restart_gaps():
    # The reference sees explicit empty cuts; the restarting Pi sees no
    # publications at all for those seconds. Neither should add any LAPs.
    reference, live = LapScatter(), LapScatter()
    for i in range(1, 4501):
        missed = 119 <= i <= 123 or 710 <= i <= 1399
        f = row(i, None if missed else 5140 + (i % 17) * .001, sequence=i + 200)
        expected = reference.ingest(f)
        if missed:
            continue
        f["lap_scatter"] = live.ingest(f)
        assert f["lap_scatter"] == expected, i
        if i in (118, 124, 709, 1400):
            # Restart on both sides of a gap, including a skipped minute anchor.
            assert live.checkpoint() == reference.checkpoint()
            live = restart(live, f)
        if i == 124:
            assert expected["windows"]["60_sec"]["n"] == 55
        if i == 1400:
            assert expected["windows"]["10_min"]["n"] == 1
            assert expected["windows"]["60_min"]["n"] == 705

    # A very long outage must expire everything without iterating the outage.
    f = row(100_000_000, 5140., sequence=100_000_200)
    f["lap_scatter"] = live.ingest(f)
    assert all(w["n"] == 1 and w["sd_ps"] is None and w["se_ps"] is None
               for w in f["lap_scatter"]["windows"].values())
    assert len(live.seconds) <= 601 and len(live.minutes) <= 1441
    restart(live, f)


def main(_argv):
    test_restart_gaps()
    acc = LapScatter()
    f = row(1, 5140.0)
    f["lap_scatter"] = acc.ingest(f)
    assert f["lap_scatter"]["windows"]["1_sec"]["sd_ps"] is None
    assert f["lap_scatter"]["windows"]["60_sec"]["n"] == 1
    f = row(2, None)
    w = acc.ingest(f)["windows"]
    assert w["1_sec"]["n"] == 0 and w["60_sec"]["n"] == 1
    f = row(3, 5140.2)
    w = acc.ingest(f)["windows"]
    close(w["60_sec"]["sd_ps"], 100 * math.sqrt(2))
    close(w["60_sec"]["se_ps"], 100)
    assert w["60_sec"]["span_seconds"] == 3

    acc = LapScatter()
    values = []
    # More than 24 hours; compare every bucket with direct sample statistics
    # at selected boundaries, including expiration, missing populations and
    # both sides of the firmware's minute-anchor discontinuity.
    for i in range(1, 86525):
        value = None if i % 101 == 0 else 5140.0 + ((i % 29) - 14) * 0.001
        values.append(value)
        f = row(i, value)
        f["lap_scatter"] = acc.ingest(f)
        if i in (1, 60, 61, 62, 600, 601, 602, 3600, 3601, 3602,
                 28801, 28802, 86400, 86401, 86402, 86524):
            for key, span in WINDOWS:
                w = f["lap_scatter"]["windows"][key]
                start = max(0, i - span)
                if span > 600 and start:
                    start = 1 + 60 * ((start + 58) // 60)
                sample = [x for x in values[start:i] if x is not None]
                assert w["start_after_update_count"] == start
                assert w["span_seconds"] == i - start and w["n"] == len(sample)
                if len(sample) > 1:
                    sd = statistics.stdev(sample) * 1000
                    close(w["sd_ps"], sd)
                    close(w["se_ps"], sd / math.sqrt(len(sample)))
                else:
                    assert w["sd_ps"] is None and w["se_ps"] is None
        if i == 4300:
            acc = restart(acc, f)
    assert len(acc.seconds) <= 601 and len(acc.minutes) <= 1441

    # Already full 8/24-hour windows survive a restart and five missing cuts.
    restored = restart(acc, f)
    for i in range(86525, 86530):
        acc.ingest(row(i, None))
    assert restored.ingest(row(86530, 5141.0)) == acc.ingest(row(86530, 5141.0))
    assert restored.checkpoint() == acc.checkpoint()
    # Never splice inconsistent counters, acquisitions, resets or models.
    w = restored.ingest(row(86532, 5140., sequence=86533))["windows"]
    assert all(x["n"] == 1 and x["span_seconds"] == 1 for x in w.values())
    changed = row(86534, 5140., sequence=86535)
    changed["photons"]["stats"]["acquisition_id"] = 2
    assert restored.ingest(changed)["windows"]["24_hour"]["n"] == 1
    w = acc.ingest(row(1, 5140.0, sequence=86531, reset=1))["windows"]
    assert w["24_hour"]["n"] == 1
    w = acc.ingest(row(2, 5140.0, sequence=86532, reset=1, model="OTHER"))["windows"]
    assert w["24_hour"]["n"] == 1
    acc.restore(row(2, 5140.0), None)
    assert acc.identity is None
    w = acc.ingest(row(50000, 5140.0))["windows"]
    assert all(x["span_seconds"] == 1 for x in w.values())
    w = acc.ingest(row(50001, 5140.0))["windows"]
    assert w["60_sec"]["sd_ps"] == w["24_hour"]["se_ps"] == 0.0
    print("PHOTONS LAP SCATTER: all windows, populations, expiration, recovery and epochs PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
