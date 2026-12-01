"""Dump a LANTERN campaign's recorded 60-SEC lap and GNSS altitude."""

import argparse
import sys

from zpnet.shared.db import open_db
from zpnet.shared.display_format import altitude_text


QUERY = """
    SELECT (p.campaign ->> 'public_count')::bigint AS sec,
           to_char(p.published_at_utc AT TIME ZONE 'UTC', 'YYYY-MM-DD HH24:MI:SS') AS utc,
           COALESCE(p.photons #>> '{stats,lap_buckets,60_sec,mean_lap_ns}',
                    p.lap_60s_ns) AS lap_ns,
           p.gnss ->> 'altitude_m' AS altitude_m
    FROM campaign_detail AS d
    CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
        schema text, campaign jsonb, published_at_utc timestamptz,
        photons jsonb, lap_60s_ns text, gnss jsonb
    )
    WHERE d.campaign_type = 'LANTERN' AND d.campaign = %s
      AND p.schema = 'PHOTONS_V1'
      AND p.campaign ->> 'public_count' IS NOT NULL
    ORDER BY d.id
"""


def main(argv):
    parser = argparse.ArgumentParser(prog="zt lantern_laps", description=__doc__)
    parser.add_argument("campaign")
    parser.add_argument("--skip", "--every", type=int, default=1, metavar="N",
                        help="print every Nth campaign second starting at 1 (default: 1)")
    args = parser.parse_args(argv[1:])
    if args.skip < 1:
        parser.error("--skip must be at least 1")

    with open_db(row_dict=True) as db:
        db.execute("SET TRANSACTION READ ONLY")
        with db.cursor(name="lantern_laps") as rows:
            rows.itersize = 64
            rows.execute(QUERY, (args.campaign,))
            print(f"{'SEC':>7}  {'TIME (UTC)':19}  {'60-SEC LAP (ns)':>15}  {'ALT m (ft)':>16}")
            printed = 0
            for row in rows:
                if (row["sec"] - 1) % args.skip:
                    continue
                lap = "---" if row["lap_ns"] is None else f"{float(row['lap_ns']):,.6f}"
                altitude = altitude_text(row["altitude_m"])
                print(f"{row['sec']:7d}  {row['utc']:19}  {lap:>15}  {altitude:>16}")
                printed += 1

    if not printed:
        print(f"No recorded seconds match campaign {args.campaign!r} and interval {args.skip}.",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
