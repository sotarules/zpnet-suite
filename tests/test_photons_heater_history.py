"""Offline checks for the read-only PHOTONS heater report."""

from contextlib import redirect_stdout
from io import StringIO
from unittest import TestCase
from unittest.mock import patch

from tests import photons_heater_history as history


def sample(seq, temp):
    return dict(status='OK', raw_temperature_c=temp, temperature_c=70, sample_sequence=seq, age_ms=200)


class HeaterReportTest(TestCase):
    def test_first_observed_trip_paired_raw_values_and_unknown_seconds(self):
        rows = {k: dict(utc='UTC', heat={'status': 'HEATING', 'relay_on': True},
                        rtd=sample(k, 30), pd=sample(k, 31)) for k in range(1, 25)}
        rows[7] = None
        rows[8]['rtd'] = dict(status='STALE', age_ms=3500, raw_temperature_c=0)
        for k in (8, 9):
            rows[k]['heat'] = {'status': 'RTD_STALE', 'relay_on': False}
        rows[10]['rtd']['sample_sequence'] = 9
        rows[15]['pd'].pop('raw_temperature_c')
        rows[16]['pd'] = None
        out = StringIO()
        with redirect_stdout(out):
            history.report('A', 23, 101, rows)
        text = out.getvalue()
        for value in ('missing campaign rows 1', 'longest gap in raw data 2 SEC',
                      'max age ms 3500', 'repeats 1  jumps >1 1',
                      'Paired campaign seconds 20  PD minus RTD C mean +1.000',
                      'RTD_STALE in window: 8', '7 missing campaign row', 'RTD_STALE/False'):
            self.assertIn(value, text)
        self.assertNotIn('23 UTC', text)

    def test_requested_sec_when_no_trip_and_no_recorded_temperatures(self):
        rows = {k: None for k in range(1, 30)}
        out = StringIO()
        with redirect_stdout(out):
            history.report('B', 23, 102, rows)
        text = out.getvalue()
        self.assertIn('RTD_STALE in window: none', text)
        self.assertIn('23 missing campaign row', text)
        self.assertIn('max age ms ?', text)
        self.assertNotIn('Paired campaign seconds', text)

    def test_history_keeps_holes_and_checks_campaign_identity(self):
        run = dict(start_after_sequence=100, public_count=4, campaign_id=108)
        anchor = dict(id=95, sequence=104, run=run)
        other = dict(sequence=102, run={**run, 'campaign_id': 107})
        with patch.object(history, '_read', side_effect=[[anchor], [anchor, other]]) as read:
            run_id, rows = history.history('NOR-H2', 3)
        self.assertEqual(run_id, 108)
        self.assertEqual(rows, {1: None, 2: None, 3: None, 4: anchor})
        self.assertEqual(read.call_args.args[1], ('NOR-H2', 95, 101, 104))
        with patch.object(history, '_read', side_effect=[[anchor], [anchor, anchor]]):
            with self.assertRaisesRegex(ValueError, 'duplicate'):
                history.history('NOR-H2', 3)

    def test_sample_steps_across_stale_wrap_and_restart(self):
        a = dict(sample_sequence=6011, sampled_at_ms32=0xFFFFFF00, status='STALE')
        b = dict(sample_sequence=6015, sampled_at_ms32=3744, status='OK')
        self.assertEqual(history.sample_step(a, b), 4000)
        self.assertEqual(history.sample_step(b, b), 0)
        self.assertIsNone(history.sample_step(b, a))
        self.assertIsNone(history.sample_step(b, {}))
        self.assertIsNone(history.sample_step(b, dict(b, sampled_at_ms32=99)))

    def test_independent_arrival_and_publication_times(self):
        def row(enter, publish, rtt, midpoint, seq):
            return dict(utc='2026-12-12T20:44:' + publish + 'Z', heat=None,
                        rtd=dict(sample_sequence=seq, sampled_at_ms32=seq * 1000),
                        timing=dict(fragment_received_at_utc='2026-12-12T20:44:' + enter + 'Z',
                                    round_trip_ms=rtt, context_after_ingress_ms=midpoint))
        rows = {18930: row('18.270', '18.293582', 12, 9, 6010),
                18931: row('19.270', '22.072075', 100, 2700, 6011),
                18932: None, 18933: row('22.700', '22.738493', 10, 10, 6015)}
        out = StringIO()
        with redirect_stdout(out):
            history.timing_report('NOR-H2', 18931, 108, rows)
        lines = out.getvalue().splitlines()
        self.assertEqual(lines[-3].split()[2:8], ['1000.0','2650.0','100.0','3778.5','6011','1000.0'])
        self.assertIn('missing campaign row', lines[-2])
        self.assertEqual(lines[-1].split()[2:8], ['?','5.0','10.0','?','6015','?'])

    def test_streams_use_publication_order_and_each_streams_own_intervals(self):
        def row(i, sec, kind='TEMPEST'):
            utc = f'2026-12-12T20:44:{sec}Z'
            return dict(id=i, sequence=1000+i, utc=utc, campaign_type=kind,
                        rtd=dict(status='OK', age_ms=200, sample_sequence=6000+i,
                                 smoothing=dict(sample_count=30)),
                        pd='5400', gnss='19000', ts=history.utc_time(utc), committed=None)
        start = row(10, 18, 'LANTERN')
        trip = row(11, 22, 'LANTERN')
        trip['rtd'] = dict(status='STALE', age_ms=4301, sample_sequence=6011, sampled_at_ms32=7000123)
        trip.update(gnss_source='2026-12-12T20:44:18.100Z', gnss_received='2026-12-12T20:44:21.317Z',
                    context_utc='2026-12-12T20:44:21.840Z')
        event = dict(ts=start['ts'], event_type='SYSTEM_STATUS', rtd=start['rtd'])
        pages = [[trip, start, row(9, 17)], [row(12, 20), row(13, 23), row(14, 36)],
                 [dict(present=True, leading=['ts'])], [event]]
        with patch.object(history, '_read', side_effect=pages), patch.object(history.time, 'sleep'), \
                redirect_stdout(StringIO()) as out:
            history.stream_report('NOR-H2', 18931, 108, {18930: start, 18931: trip})
        text = out.getvalue()
        lines = [line.split() for line in text.splitlines() if line.startswith('20:44:')]
        self.assertEqual(lines[2][1:5], ['C', '1012', '3000', '6012'])
        self.assertEqual(lines[3][1:8], ['P*', '1011', '4000', '6011', '4301', 'STALE', '?'])
        self.assertEqual(lines[3][-5:-2], ['7000123', '3217', '20:44:21.840'])
        self.assertEqual(lines[3][-2:], ['0', '?'])
        self.assertIn('18930 and 18931 in these rows: 1', text)
        self.assertNotIn('20:44:36', text)
        self.assertIn('SYSTEM_STATUS RTD 6010 OK age 200 ms', text)

    def test_missing_coverage_does_not_imply_a_clocks_outage(self):
        with patch.object(history, 'stream_rows', return_value=[]), \
                patch.object(history, '_read', return_value=[dict(present=False)]), \
                redirect_stdout(StringIO()) as out:
            history.stream_report('A', 5, 1, {5: dict(id=1, utc='2026-12-12T20:44:22Z')})
        self.assertIn('No CLOCKS publications found in this bounded search', out.getvalue())
        self.assertIn('zpnet_events unavailable', out.getvalue())
        with self.assertRaisesRegex(ValueError, 'No published PHOTONS row'):
            history.stream_report('A', 5, 1, {5: None})

    def test_bounded_events_can_cross_an_id_page_and_reorder_by_timestamp(self):
        center = history.utc_time('2026-12-12T20:44:22Z')
        def event(i, delta):
            return dict(id=i, ts=center + history.timedelta(seconds=delta),
                        event_type=f'TEST_{i}', rtd=None)
        page = [event(i, 90) for i in range(300, 46, -1)] + [event(46, 5), event(45, -31)]
        pages = [[dict(present=True, leading=['id'])], page, [event(44, -4)]]
        with patch.object(history, '_read', side_effect=pages) as read, patch.object(history.time, 'sleep'), \
                redirect_stdout(StringIO()) as out:
            history.event_report(center)
        self.assertIn('WHERE id < %s', read.call_args.args[0])
        self.assertEqual(read.call_args.args[1][-1], 45)
        text = out.getvalue()
        self.assertLess(text.index('TEST_44'), text.index('TEST_46'))
        self.assertNotIn('TEST_45', text)
        self.assertIn('Bounded ID search', text)

    def test_optional_events_skip_unindexed_archive_and_handle_cancellation_once(self):
        center = history.utc_time('2026-12-12T20:44:22Z')
        with patch.object(history, '_read', return_value=[dict(present=True, leading=[])]) as read, \
                redirect_stdout(StringIO()) as out:
            history.event_report(center)
        self.assertIn('skipped', out.getvalue())
        self.assertEqual(read.call_count, 1)
        for error in (history.QueryCanceled, history.LockNotAvailable):
            pages = [[dict(present=True, leading=['id'])], error('timeout')]
            with patch.object(history, '_read', side_effect=pages) as read, redirect_stdout(StringIO()) as out:
                history.event_report(center)
            self.assertIn('lookup incomplete', out.getvalue())
            self.assertEqual(read.call_count, 2)
