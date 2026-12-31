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


def delay_line(row):
    original = line(row)  # same event, pair and peak accounting as PF1/PF2
    f, seq = row["pilot"], int(row["seq"])
    if f is None or not f["enabled"]:
        return original
    if "delay" not in f:
        return f"{seq:8}  NO DELAY DETAIL"
    d, p = f["delay"], row["p"]
    rise, fall = d["rise_peer"], d["fall_peer"]
    both = d["rise_pending_at_entry"] if rise else 0
    missed = d["rise_unclassified"] if rise else 0
    if (rise != f["rise"]["d0"] or fall != f["fall"]["d0"]
            or not 0 <= both <= rise or not 0 <= missed <= rise):
        raise ValueError(f"{seq} peer totals disagree")
    gap = "--"
    if rise:
        low, high = d["rise_gap_min"], d["rise_gap_max"]
        if not 0 <= low <= high:
            raise ValueError(f"{seq} inconsistent rise handoff")
        gap = f"{low}-{high}"

    bands = ("lo", "pk", "hi")
    lo, pk, hi = (d[b + "_n"] for b in bands)
    other = p["pairs"] - lo - pk - hi
    if min(lo, pk, hi, other) < 0 or pk != p["peak_pairs"]:
        raise ValueError(f"{seq} peak accounting mismatch")
    for side, key in (("rise", "_r"), ("fall", "_f")):
        total = sum(f[side][v + "s"] for v in VERDICTS)
        grouped = sum(d[b + key] for b in bands)
        if grouped > total or (not other and grouped != total):
            raise ValueError(f"{seq} {side} band sums disagree")

    def compare(b):
        n = d[b + "_n"]
        def delta(k):
            if not pk or not n:
                return "     --"
            return f"{d[b+k]/n - d['pk'+k]/pk:+7.2f}"
        return f"{n:4} {delta('_r')} {delta('_f')}"

    done = int(row["done"])
    return (f"{seq:8} {done:4} | {rise:3} {both:4} {gap:>9} {missed:4} |"
            f" {fall:3} {p['pending']:3} {p['masked']:3} | {p['pairs']:4} {pk:4} {other:4} |"
            f" {compare('lo')} | {compare('hi')}")


def delay_test():
    a = dict.fromkeys(CONTEXTS + [v+k for v in VERDICTS for k in "0nksq"], 0)
    def edge(samples):
        return dict(a, thread=4, d0=1, e0=3, en=3, ek=1,
                    es=sum(samples), eq=sum(x*x for x in samples))
    f = dict(schema="PHOTONS_FORENSICS_V1", enabled=True,
             rise=edge([3041, 3085, 3100]), fall=edge([3084, 3084, 3089]))
    r = dict(seq="14", pilot=f, done="4", p=dict(pairs=3, peak_pairs=1, pending=0, masked=0))
    assert "NO DELAY DETAIL" in delay_line(r)
    f["delay"] = d = dict(rise_peer=1, fall_peer=1, rise_pending_at_entry=1,
        rise_unclassified=0, rise_gap_min=42, rise_gap_max=42,
        lo_n=1, lo_r=3041, lo_f=3084, pk_n=1, pk_r=3085, pk_f=3084,
        hi_n=1, hi_r=3100, hi_f=3089)
    out = " ".join(delay_line(r).split())
    assert "42-42" in out and "-44.00 +0.00" in out and "+15.00 +5.00" in out
    for key in ("lo_f", "rise_peer", "pk_n"):
        d[key] += 1
        try:
            delay_line(r)
        except ValueError:
            pass
        else:
            raise AssertionError(key)
        d[key] -= 1
    # HOLD leaves all pairs outside the three groups.
    f["rise"]["ek"] = f["fall"]["ek"] = r["p"]["peak_pairs"] = 0
    for b in ("lo", "pk", "hi"):
        for k in ("_n", "_r", "_f"):
            d[b+k] = 0
    assert "3 0 3 | 0 -- --" in " ".join(delay_line(r).split())


def self_test():
    delay_test()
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
        print("PASS peer timing, paired bands, HOLD, saved contexts, paired moments, peak retention, legacy, OFF and mismatch")
        return
    raise AssertionError("unbalanced fall accepted")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("campaign", nargs="?")
    p.add_argument("--last", type=int)
    view = p.add_mutually_exclusive_group()
    view.add_argument("--delay", action="store_true", help="peer witnesses and matched edge differences by DRACONIAN band")
    view.add_argument("--detail", action="store_true", help="mean/sample SD by paired verdict in DWT cycles")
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
    if args.delay:
        print("RP/FP detector pending at peer exit, BOTH rise pending at both checks, GAP peer exit stamp to rise entry (cycles), DIFF RP without ordinary delay verdict")
        print("PND fall pending at rise exit, MSK fall pending while masked. REST held or outside histogram. LO/HI earlier/later rise groups vs peak.")
        print("dR and dF are same-pair mean differences in DWT cycles. Grouping by rise forces the sign of dR. No inferred delay is subtracted.")
        print("     SEQ DONE |  RP BOTH       GAP DIFF |  FP PND MSK | PAIR PEAK REST |   LO      dR      dF |   HI      dR      dF")
    else:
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
        print(delay_line(row) if args.delay else line(row, args.detail))
        last = seq
    if last is None:
        raise SystemExit("No PHOTONS records found")


if __name__ == "__main__":
    main()
