"""zt photons_nor14_witness_test — offline NOR14-QFI, NOR14-Q and RAW checks."""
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
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID


def records(*, qfi=False):
    history, counts = LapScatter(), {}
    for seq in range(1, 63):
        row = observation(seq, 800, counts, 475)
        ph = row['photons']
        acq = QFI4_ACQUISITION_ID if qfi else RAW500_ACQUISITION_ID
        ph['stats']['acquisition_id'] = row['measurement']['acquisition_id'] = acq
        ph['race']['pulse_ns'] = 4000 if qfi else 500
        # Paired n deliberately differs from the firmware accepted population.
        n = 799 if seq % 2 else 800
        # Any learned source can happen to equal the fixed fallback.
        w = .33 if seq % 2 or seq in (2, 62) else .35
        reason = 'NO_COVERAGE' if seq % 2 else 'APPLIED'
        if qfi and seq == 60:
            reason = 'PROVISIONAL'
        elif seq == 61:
            reason = 'INTERPOLATED'
        elif seq == 62:
            reason = 'CLAMPED'
        ph['core']['input_count'] = 800
        ph['nor14'] = dict(population='POST_SEED_PRE_CORE', n=n, input=800, enabled=1, changes=0,
                           r=3084*n, f2=6120*n, cps=600_000_000, tx_outlier=0)
        if qfi:
            ph['nor14'].update(schema='NOR14_GPIO_FALL_IRQ_V1', missing_fall=800-n,
                               delayed_fall=0, width_outlier=0)
        else:
            ph['nor14'].update(schema='NOR14_GPIO_BRACKET_V1', timeout=800-n, low_first=0, wide=0)
        pd = ph['pd_out']
        low = pd['low1_mv']
        lap = 5140 - 40*w
        row['nor12r'] = nor12r.raw_result(row)
        row['nor14_alpha'] = dict(n=n, status='OK', fall_weight=w, lap_ns=lap,
                                  population='POST_SEED_PRE_CORE')
        row['nor14_calibration'] = dict(status='HEALTH' if seq == 3 else reason, seed=.33,
                                       fall_weight=w, fixed_ns=5126.8, lap_ns=lap, revision=201,
                                       policy='WELFORD_MEAN', profile='ClosedQH1FI' if qfi else 'ClosedQH1',
                                       direction='ASC',
                                       q=(270 - low) / (pd['high1_mv'] - low))
        pi = row['nor12r'] = nor12r.q_result(row, model='NOR14-QFI' if qfi else 'NOR14-Q')
        history.ingest(row)
        pi['lap_buckets'] = history.corrected_buckets(row)
        yield seq, None, row


class Witness(unittest.TestCase):
    def test_qfi_uses_recorded_threshold_and_isolates_changes(self):
        rows = records(qfi=True)
        early, late = next(rows), next(rows)
        for data, threshold in ((early, 349), (late, 375.25)):
            row = data[2]
            pd = row['photons']['pd_out']
            row['nor12r']['q'] = (threshold - pd['low1_mv']) / (pd['high1_mv'] - pd['low1_mv'])
            row['laser_dac'] = dict(mode='MANUAL', threshold_mv=threshold)
            self.assertEqual(witness.parse_row(*data).threshold_mv, threshold)
            # The SQL projection carries these as top-level fields.
            row.update(drive='SERVO', threshold_mv=threshold)
        cuts = [witness.parse_row(*x) for x in (early, late)]
        self.assertEqual(len(witness.split_epochs(cuts)), 2)
        late[2]['threshold_mv'] = 349
        with self.assertRaisesRegex(ValueError, "threshold fraction"):
            witness.parse_row(*late)
        del early[2]['laser_dac'], early[2]['threshold_mv']
        self.assertIsNone(witness.parse_row(*early).threshold_mv)

    def test_qfi_closure_and_provenance(self):
        data = list(records(qfi=True))
        with patch.object(witness, 'database_rows', return_value=reversed(data)), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(witness.main(['witness', '--require-nor14qfi', '--jsonl']), 0)
        summary = json.loads(out.getvalue().splitlines()[-1])
        self.assertEqual((summary['nor14qfi_60s_checked'], summary['nor14q_60s_checked']), (3, 0))
        self.assertEqual(json.loads(out.getvalue().splitlines()[-2])['nor12r']['seconds']['PROVISIONAL'], 1)
        bucket = data[-1][2]['nor12r']['lap_buckets']['60_sec']
        self.assertEqual(bucket['provisional_seconds'], 1)
        minute = [witness.parse_row(*args) for args in data[-60:]]
        with patch.dict(bucket, provisional_seconds=0), self.assertRaisesRegex(ValueError, 'provisional count'):
            witness.check_q_minute(minute, bucket)
        _, _, row = data[0]
        ph, pi = row['photons'], row['nor12r']
        for item, changes in ((pi, dict(model='NOR14-Q')), (pi, dict(profile='ClosedQH1')),
                              (ph['race'], dict(pulse_ns=500)), (ph['nor14'], dict(delayed_fall=1)),
                              (ph['nor14'], dict(schema='NOR14_GPIO_BRACKET_V1')),
                              (ph['nor14'], dict(f2=ph['nor14']['f2']+1))):
            with patch.dict(item, changes), self.assertRaises(ValueError):
                witness.parse_row(1, None, row)
        with patch.object(witness, 'database_rows', return_value=records()), redirect_stdout(io.StringIO()):
            self.assertEqual(witness.main(['witness', '--require-nor14qfi']), 2)

    def test_high1_witness_checks_adc_separation_and_crossover_without_low1(self):
        data = list(records(qfi=True))
        for _, _, row in data:
            pi = row["nor12r"]
            pd = row["photons"]["pd_out"]
            del pd["low1_mv"]
            pi.update(model="NOR14-HIGH1", high1_mv=pd["high1_mv"], q=None, delta_ns=-40., crossover=False)
        with patch.object(witness, "database_rows", return_value=reversed(data)), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(witness.main(["witness", "--require-nor14high1", "--jsonl"]), 0)
        self.assertEqual(json.loads(out.getvalue().splitlines()[-1])["nor14high1_60s_checked"], 3)
        item = data[-1][2]["nor12r"]
        for change in (dict(high1_mv=1.), dict(delta_ns=40.), dict(crossover=True), dict(b_ns=.1)):
            with patch.dict(item, change), self.assertRaises(ValueError):
                witness.parse_row(*data[-1])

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
        for _, _, row in data[59:]:
            row['nor12r']['lap_buckets']['60_sec'].pop('provisional_seconds', None)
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
        self.assertIn('APPLIED=30 INTERPOLATED=1 CLAMPED=1 PROVISIONAL=0 FIXED=29 UNAVAILABLE=1', text)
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
