"""PHOTONS saved-context pilot. One row per stored second, before and after DRACONIAN."""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from zpnet.shared.report_db import add_read_arguments, campaign_rows, validate_read_arguments

SQL = """SELECT id, schema #>> '{}' AS report_schema, sequence #>> '{}' AS seq,
         photons->'forensics' AS pilot, photons->'pathology' AS p,
         photons #>> '{race,completed_this_fragment}' AS done"""
VERDICTS = "ueod"
CONTEXTS = "none thread launch spin handler".split()


def moments(n, total, squares):
    if not n:
        return "--"
    spread = math.sqrt((n*squares-total*total)/(n*(n-1))) if n > 1 else None
    sd = "--" if spread is None else f"{spread:.2f}"
    return f"{total/n:.2f}/{sd}"


def line(row, detail=False):
    seq, f = int(row["seq"]), row["pilot"]
    prefix = f"{seq:8}"
    if f is None:
        return prefix + "  NO PILOT"
    if f["schema"] != "PHOTONS_FORENSICS_V1":
        raise ValueError(f"{seq} unsupported pilot schema")
    p = row["p"]
    done = int(row["done"])
    prefix += f" {done:4} {p['pairs']:4} {p['peak_pairs']:4}"
    if not f["enabled"]:
        return prefix + "  OFF"
    extra = []
    for side in ("rise", "fall"):
        a = f[side]
        totals = [sum(a[v+k] for v in VERDICTS) for k in "0nk"]
        if (totals != [done, p["pairs"], p["peak_pairs"]]
                or sum(a[c] for c in CONTEXTS) != done):
            raise ValueError(f"{seq} {side} accounting mismatch {totals}")
        prefix += " | " + " ".join(f"{a[c]:4}" for c in CONTEXTS)
        values = []
        for v in VERDICTS:
            count, n, kept, s, q = (a[v+k] for k in "0nksq")
            if not 0 <= kept <= n <= count or n*q < s*s or (not n and (s or q)):
                raise ValueError(f"{seq} {side} {v} invalid moments or retention")
            values.append(f"{count}/{n}/{kept}")
            if detail and n:
                extra.append(f"{side[0].upper()}{v.upper()} {moments(n,s,q)}")
        prefix += "  " + " ".join(values)
    return prefix + ("  " + "  ".join(extra) if extra else "")


def self_test():
    a = dict.fromkeys(CONTEXTS + [v+k for v in VERDICTS for k in "0nksq"], 0)
    a.update(thread=2, none=1, e0=2, en=2, ek=1, es=6127, eq=3041**2+3086**2, u0=1)
    f = dict(schema="PHOTONS_FORENSICS_V1", enabled=True, rise=a, fall=a.copy())
    r = dict(seq="13", pilot=f, done="3", p=dict(pairs=2, peak_pairs=1))
    assert "3063.50/31.82" in line(r, True)
    assert "NO PILOT" in line(dict(r, pilot=None))
    assert "OFF" in line(dict(r, pilot=dict(f, enabled=False)))
    f["fall"]["ek"] = 0
    try:
        line(r)
    except ValueError as e:
        assert "accounting mismatch" in str(e)
        print("PASS saved contexts, paired moments, peak retention, legacy, OFF and mismatch")
        return
    raise AssertionError("unbalanced fall accepted")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("campaign", nargs="?")
    p.add_argument("--last", type=int)
    p.add_argument("--detail", action="store_true", help="mean/sample SD by paired verdict in DWT cycles")
    p.add_argument("--self-test", action="store_true")
    add_read_arguments(p)
    args = p.parse_args()
    validate_read_arguments(p, args)
    if args.self_test:
        return self_test()
    if args.last is None and args.campaign is None:
        args.last = 12
    if args.last is not None and args.last <= 0:
        p.error("--last must be positive")
    rows = campaign_rows(args.campaign, SQL, args, descending=args.last is not None, limit=args.last)
    if args.last:
        rows = reversed(list(rows))
    print("SEQ DONE PAIR PEAK | RISE | FALL    Each side: NONE THREAD LAUNCH SPIN HANDLER then U E O D")
    print("U unknown / E eligible / O on-time spin / D recent peer. Each triplet = events/pairs/peak.")
    print("NONE includes absent fall frames. ELIGIBLE does not establish timing.")
    last = build = None
    for row in rows:
        seq = int(row["seq"])
        if last is not None and seq != last+1:
            print(f"Sequence break {last} -> {seq}")
        if row["pilot"] and build != row["pilot"]["build"]:
            build = row["pilot"]["build"]
            print("Build", build)
        print(line(row, args.detail))
        last = seq
    if last is None:
        raise SystemExit("No PHOTONS records found")


if __name__ == "__main__":
    main()
