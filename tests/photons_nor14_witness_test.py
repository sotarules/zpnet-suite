"""zt photons_nor14_witness_test — offline NOR14-Q and independent RAW checks."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_voltage_witness as witness
from tests.photons_raw500_test import observation
from zpnet.processes.photons import nor12r
from zpnet.processes.photons.lap_scatter import LapScatter


def records():
    history, counts = LapScatter(), {}
    for seq in range(1, 63):
        row = observation(seq, 800, counts, 475)
        # Paired n deliberately differs from the firmware accepted population.
        n = 799 if seq % 2 else 800
        # Any learned source can happen to equal the fixed fallback.
        w = .33 if seq % 2 or seq in (2, 62) else .35
        reason = 'NO_COVERAGE' if seq % 2 else 'APPLIED'
        if seq == 61:
            reason = 'INTERPOLATED'
        elif seq == 62:
            reason = 'CLAMPED'
        row['photons']['nor14'] = dict(population='POST_SEED_PRE_CORE', n=n,
                                       r=3084*n, f2=6120*n, cps=600_000_000)
        pd = row['photons']['pd_out']
        low = pd['low1_mv']
        lap = 5140 - 40*w
        row['nor12r'] = nor12r.raw_result(row)
        row['nor14_alpha'] = dict(n=n, status='OK', fall_weight=w, lap_ns=lap,
                                  population='POST_SEED_PRE_CORE')
        row['nor14_calibration'] = dict(status='HEALTH' if seq == 3 else reason, seed=.33,
                                       fall_weight=w, fixed_ns=5126.8, lap_ns=lap, revision=201,
                                       policy='WELFORD_MEAN', profile='ClosedQH1', direction='ASC',
                                       q=(270 - low) / (pd['high1_mv'] - low))
        pi = row['nor12r'] = nor12r.q_result(row)
        history.ingest(row)
        pi['lap_buckets'] = history.corrected_buckets(row)
        yield seq, None, row


class Witness(unittest.TestCase):
    def test_q_and_raw_per_second(self):
        seq, _, row = next(records())
        obs = witness.parse_row(seq, None, row)
        self.assertEqual((obs.pi_model, obs.raw_ns, obs.nor12r['lap_ns']), ('NOR14-Q', 5150., 5126.8))
        for err in (dict(raw_ns=5126.8), dict(fall_weight=.35), dict(source='APPLIED'), dict(n=800), dict(q=.9)):
            with patch.dict(row['nor12r'], err), self.assertRaises(ValueError):
                witness.parse_row(seq, None, row)
        row['photons']['nor14']['f2'] += 1
        with self.assertRaisesRegex(ValueError, 'paired LAP'):
            witness.parse_row(seq, None, row)

    def test_mixed_minutes(self):
        data = list(records())
        # The first two windows predate clamping and the first also predates interpolation.
        data[59][2]['nor12r']['lap_buckets']['60_sec'].pop('interpolated_seconds', None)
        for _, _, row in data[59:61]:
            row['nor12r']['lap_buckets']['60_sec'].pop('clamped_seconds', None)

        def report(expected, *args):
            out = io.StringIO()
            with patch.object(witness, 'database_rows', return_value=reversed(data)), redirect_stdout(out):
                rc = witness.main(['witness', '--require-nor14q', *args])
            self.assertEqual(rc, expected, out.getvalue()[-800:])
            return out.getvalue()

        text = report(0)
        self.assertIn('APPLIED=30 INTERPOLATED=1 CLAMPED=1 FIXED=29 UNAVAILABLE=1', text)
        self.assertIn('NOR14-Q INTERPOLATED wF=0.330000', text)
        self.assertIn('NOR14-Q CLAMPED wF=0.330000', text)
        self.assertIn('FIXED NO_COVERAGE wF=0.330000', text)
        lines = report(0, '--jsonl').splitlines()
        self.assertEqual(json.loads(lines[-2])['nor12r']['seconds']['CLAMPED'], 1)
        self.assertEqual(json.loads(lines[-1])['nor14q_60s_checked'], 3)
        bucket = data[-1][2]['nor12r']['lap_buckets']['60_sec']
        for key in ('sample_count', 'applied_mean_lap_ns', 'mean_lap_ns', 'fixed_seconds',
                    'interpolated_seconds', 'clamped_seconds'):
            with patch.dict(bucket, {key: bucket[key] + 1}):
                self.assertIn('NOR14-Q 60-SEC bucket error', report(2))


if __name__ == '__main__':
    unittest.main(verbosity=2)
