"""One PHOTONS verdict row per stored second, including DRACONIAN holds."""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from zpnet.shared.report_db import add_read_arguments, campaign_rows, validate_read_arguments

SQL = """SELECT id, schema #>> '{}' AS report_schema, sequence #>> '{}' AS seq,
         photons->'pathology' AS p, photons->'race' AS race, photons->'core' AS core"""
CAUSES = "pps ocxo1 ocxo2 qtimer cont pd adc other".split()
RISE = ["on_time", "unknown"] + ["r_" + c for c in CAUSES]
FALL = "irq off missing masked rearm high_pin pending budget".split() + ["f_" + c for c in CAUSES]
CONTEXT = "launch spin preempt basepri pairs launch_pairs peak_pairs launch_peak".split()
WIDTHS = ([8, 4, 4, 3, 3], [4, 4] + [2]*8, [4, 3, 3, 3, 3, 2, 3, 3] + [2]*8, [4]*9)


def columns(*groups):
    return " | ".join(" ".join(str(n).rjust(w) for n, w in zip(group, widths))
                      for group, widths in zip(groups, WIDTHS))


PEERS = "P 1 2 Q C PD AD ?".split()
HEAD = columns("SEQ DONE MISS EAR BAD".split(), ["OK", "UNK"] + PEERS,
               "IRQ OFF MIS MSK ARM HI PND BUD".split() + PEERS,
               "LCH SPIN PRE BP PAIR L/IN PEAK L/PK KEEP".split())


def line(row):
    seq, p = int(row["seq"]), row["p"]
    if p is None:
        return f"{seq:8}  NO VERDICTS"
    if p["schema"] != "PHOTONS_PATHOLOGY_V1":
        raise ValueError(f"{seq} unsupported pathology schema {p['schema']}")
    r = row["race"]
    done, miss = r["completed_this_fragment"], r["missed_this_fragment"]
    rise, fall = ([p[k] for k in keys] for keys in (RISE, FALL))
    closed = r["attempts_this_fragment"] + r["pending_return_count_previous"] - r["pending_return_count"]
    if not (closed == done + miss and sum(rise) == sum(fall) == done and p["early_miss"] <= miss):
        raise ValueError(f"{seq} accounting mismatch closed={closed} done={done} missed={miss} "
                         f"early={p['early_miss']} rise={sum(rise)} fall={sum(fall)}")
    return columns([seq, done, miss, p["early_miss"], r["rejected_launch_timing_this_fragment"]],
                   rise, fall, [p[k] for k in CONTEXT] + [row["core"]["retained_count"]])


def self_test():
    p = dict.fromkeys(RISE + FALL + CONTEXT, 0)
    p.update(schema="PHOTONS_PATHOLOGY_V1", early_miss=1, unknown=2, r_pps=1, irq=2, pending=1)
    r = dict(attempts_this_fragment=3, pending_return_count_previous=1, pending_return_count=0,
             completed_this_fragment=3, missed_this_fragment=1, rejected_launch_timing_this_fragment=0)
    row = dict(seq=42, p=p, race=r, core=dict(retained_count=0))
    totals, rises, falls, context = (v.split() for v in line(row).split("|"))
    assert totals == ["42", "3", "1", "1", "0"] and rises[:3] == ["0", "2", "1"]
    assert falls[0] == "2" and falls[6] == "1" and context == ["0"]*9
    assert len(line(row)) == len(HEAD)
    assert "NO VERDICTS" in line(dict(seq=41, p=None))
    p["irq"] += 1
    try:
        line(row)
    except ValueError as error:
        assert "accounting mismatch" in str(error)
        print("PASS carry-in, early miss, HOLD, legacy data and mismatched verdict totals")
        return
    raise AssertionError("missed fall mismatch")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", nargs="?", help="default is latest 12 records including idle")
    parser.add_argument("--last", type=int, help="latest N records in chronological order")
    parser.add_argument("--self-test", action="store_true")
    add_read_arguments(parser)
    args = parser.parse_args()
    validate_read_arguments(parser, args)
    if args.self_test:
        return self_test()
    if args.last is None and args.campaign is None:
        args.last = 12
    if args.last is not None and args.last <= 0:
        parser.error("--last must be positive")
    rows = campaign_rows(args.campaign, SQL, args, descending=args.last is not None, limit=args.last)
    if args.last:
        rows = reversed(list(rows))
    print("Races (EAR subset of MISS, BAD stretched return) | RISE | FALL | Context and selection")
    print("P PPS, 1/2 OCXOs, Q QTimer, C continuation, PD detector, AD ADC, ? other delay")
    print("Fall IRQ timestamped, OFF disabled/injected, MIS missing, MSK masked, ARM low on rearm, "
          "HI pin high, PND pending at rise exit, BUD rise reached width budget")
    print("LCH during launch, SPIN shadow, PRE lower IRQ active, BP nonzero BASEPRI (overlap allowed)")
    print("PAIR before peak selection, PEAK selected pairs, L/IN and L/PK launch subsets, KEEP final CORE rises")
    print(HEAD)
    prev = None
    for row in rows:
        seq = int(row["seq"])
        if prev is not None and seq != prev + 1:
            print(f"Sequence break {prev} -> {seq}")
        print(line(row))
        prev = seq
    if prev is None:
        raise SystemExit("No PHOTONS records found")


if __name__ == "__main__":
    main()
