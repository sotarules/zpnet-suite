"""Read-only chronological PHOTONS normalization comparison.

Usage:
    zt photons_compare NOR15-Coyote-1
    zt photons_compare NOR15-Coyote-1 --block 300
    zt photons_compare NOR15-Coyote-1 --block 1 --csv
    zt photons_compare NOR15-Coyote-1 --self-test
"""

from __future__ import annotations

import argparse
import csv
import statistics as st
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_sd_analyzer as sd
from tests.photons_nor14 import projection, moments, temperature


TIMING = ("raw", "rise", "fall", "lap")
ENVIRONMENT = ("alt", "high", "low", "rtd", "pd", "outside")
VALUES = TIMING + ENVIRONMENT + ("separation", "q")


def decode(row):
    edge = row["edge"]
    paired = moments(edge) if edge and edge["n"] else {}

    high = sd.num(row["high"])
    low = sd.num(row["low"])
    threshold = sd.num(row["threshold_mv"])

    q = None
    if None not in (high, low, threshold) and high != low:
        q = (threshold - low) / (high - low)

    return dict(
        sequence=int(row["sequence"]),
        utc=row["ts"],
        raw=sd.num(row["raw"]),
        rise=paired.get("rise_ns"),
        fall=paired.get("fall_ns"),
        lap=sd.num(row["lap_ns"]),
        separation=paired.get("diff_ns"),
        alt=sd.num(row["altitude"]),
        high=high,
        low=low,
        q=q,
        rtd=temperature(row, "rtd"),
        pd=temperature(row, "pd"),
        outside=sd.num(row["outside"]),
        pairs=edge["n"] if edge else 0,
        inputs=edge["input"] if edge else 0,
        model=row["pi_model"],
        revision=row["lap_revision"],
        source=row["lap_source"],
        reason=row["lap_reason"],
        dac=row["dac"],
        threshold=threshold,
        reset=row["reset"],
        acquisition=row["acq"],
        mode=row["dac_mode"],
        weight=sd.num(row["lap_wf"]),
    )


def identity(row):
    return tuple(row[k] for k in (
        "model", "revision", "dac", "threshold",
        "reset", "acquisition", "mode"
    ))


def mean(rows, key):
    values = [r[key] for r in rows if r[key] is not None]
    return st.fmean(values) if values else None


def summarize(rows, origin):
    first, last = rows[0], rows[-1]

    # All four timing means use exactly the same seconds.
    matched = [
        r for r in rows
        if all(r[k] is not None for k in TIMING)
    ]

    result = {
        "utc": first["utc"].strftime("%H:%M:%S"),
        "sec": first["sequence"] - origin,
        "sequence": first["sequence"],
        "seconds": len(rows),
        "span": last["sequence"] - first["sequence"] + 1,
        "matched": len(matched),
        "model": first["model"],
        "revision": first["revision"],
        "dac": first["dac"],
        "threshold": first["threshold"],
        "mode": first["mode"],
    }

    for key in VALUES:
        population = matched if key in TIMING else rows
        result[key] = mean(population, key)

    for key in TIMING:
        values = [r[key] for r in matched]
        result[key + "_sd_ps"] = (
            st.stdev(values) * 1000
            if len(values) > 1 else None
        )

    # Preserve RAW even during normalization outages.
    result["raw_all"] = mean(rows, "raw")
    result["lap_all"] = mean(rows, "lap")

    pairs = sum(r["pairs"] for r in rows)
    inputs = sum(r["inputs"] for r in rows)

    result["pairs"] = pairs
    result["lost"] = inputs - pairs
    result["yield_pct"] = (
        100 * pairs / inputs if inputs else None
    )

    result["sources"] = "|".join(
        f"{k}:{v}"
        for k, v in sorted(
            Counter(str(r["source"]) for r in rows).items()
        )
    )

    result["reasons"] = "|".join(
        f"{k}:{v}"
        for k, v in sorted(
            Counter(str(r["reason"]) for r in rows).items()
        )
    )

    return result


def blocks(source, size):
    pending = []
    origin = None

    for row in source:
        if origin is None:
            origin = row["sequence"]

        if pending:
            prior = pending[-1]
            if (
                row["sequence"] != prior["sequence"] + 1
                or identity(row) != identity(prior)
                or len(pending) >= size
            ):
                yield summarize(pending, origin)
                pending = []

        pending.append(row)

    if pending:
        yield summarize(pending, origin)


def fmt(value, width=10, digits=3, signed=False):
    if value is None:
        return f"{'---':>{width}}"

    spec = "+" if signed else ""
    return f"{value:{spec}{width}.{digits}f}"


def add_deltas(row, baseline):
    for key in (*TIMING, "alt"):
        a, b = row[key], baseline[key]
        row["delta_" + key] = (
            a - b if a is not None and b is not None
            else None
        )


def report(source, args):
    baseline = None
    writer = None
    count = 0

    for row in blocks(source, args.block):
        if baseline is None:
            baseline = dict(row)

        add_deltas(row, baseline)
        count += 1

        if args.csv:
            if writer is None:
                writer = csv.DictWriter(
                    sys.stdout, fieldnames=list(row)
                )
                writer.writeheader()

            writer.writerow(row)
            continue

        if count % 30 == 1:
            print()
            print(
                "UTC          SEC   ALT(m)"
                "         RAW          RL          FL         LAP"
                "      dRAW       dRL       dFL      dLAP"
                "       F-R    HIGH     LOW"
                "     RTD      PD     OUT"
                "      q   N/SEC LOST"
            )

        print(
            f"{row['utc']} {row['sec']:7d}"
            + fmt(row["alt"], 9, 1)
            + "".join(fmt(row[k], 12, 6) for k in TIMING)
            + "".join(
                fmt(row["delta_" + k], 10, 4, True)
                for k in TIMING
            )
            + fmt(row["separation"], 10, 3, True)
            + fmt(row["high"], 8, 2)
            + fmt(row["low"], 8, 2)
            + fmt(row["rtd"], 8, 3)
            + fmt(row["pd"], 8, 3)
            + fmt(row["outside"], 8, 2)
            + fmt(row["q"], 7, 4)
            + f" {row['matched']:3d}/{row['seconds']:<3d}"
            + f" {row['lost']:4d}"
        )

        if row["matched"] != row["seconds"]:
            print(
                f"  COVERAGE: {row['sources']} "
                f"REASONS: {row['reasons']} "
                f"RAW_ALL: {fmt(row['raw_all'])}"
            )

    print(
        f"\nComparison complete: {count:,} blocks",
        file=sys.stderr
    )

    return 0 if count else 1


def self_test():
    from datetime import datetime, timezone

    def sample(seq, raw, rise, fall, lap):
        row = dict.fromkeys(VALUES)
        row.update(
            sequence=seq,
            utc=datetime.now(timezone.utc),
            raw=raw,
            rise=rise,
            fall=fall,
            lap=lap,
            pairs=850,
            inputs=850,
            model="NOR15",
            revision="3",
            source="APPLIED",
            reason="APPLIED",
            dac="48496",
            threshold=375,
            reset="1",
            acquisition="QFI4",
            mode="MANUAL",
            alt=100,
        )
        return row

    rows = [
        sample(100, 5150, 5150, 5125, 5143),
        sample(101, 5152, 5152, 5127, 5145),
        sample(102, 5154, 5154, 5129, None),
    ]

    result = list(blocks(rows, 2))

    assert len(result) == 2
    assert result[0]["raw"] == 5151
    assert result[0]["lap"] == 5144
    assert result[0]["matched"] == 2
    assert result[0]["yield_pct"] == 100

    assert result[1]["matched"] == 0
    assert result[1]["lap"] is None
    assert result[1]["raw_all"] == 5154

    add_deltas(result[0], result[0])
    assert result[0]["delta_lap"] == 0

    rows[1]["dac"] = "45875"
    assert len(list(blocks(rows, 60))) == 3

    rows[1]["dac"] = "48496"
    rows[2]["sequence"] = 105
    assert len(list(blocks(rows, 60))) == 2

    print("PASS: matched populations, RAW preservation, "
          "deltas, configuration boundaries and gaps")

    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument("campaign", nargs="?")
    parser.add_argument("--block", type=int, default=60)
    parser.add_argument("--csv", action="store_true")
    parser.add_argument("--seq-start", type=int)
    parser.add_argument("--seq-end", type=int)
    parser.add_argument("--self-test", action="store_true")

    from zpnet.shared.report_db import (
        add_read_arguments,
        validate_read_arguments,
    )

    add_read_arguments(parser)
    args = parser.parse_args()
    validate_read_arguments(parser, args)

    if args.self_test:
        return self_test()

    if not args.campaign or args.block < 1:
        parser.error("Supply a campaign and positive block size")

    source = sd.scan(
        [args.campaign],
        args,
        projection=projection(
            args.seq_start,
            args.seq_end,
        ),
    )

    return report((decode(row) for row in source), args)


if __name__ == "__main__":
    raise SystemExit(main())