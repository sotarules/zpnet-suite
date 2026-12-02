"""Exercise the read-only raw_cycles report against the OneHour1 VCLOCK excursion."""

from contextlib import redirect_stdout
from io import StringIO
from unittest import TestCase
from unittest.mock import patch

from tests import raw_cycles


PERIOD = 599_996_920


def evidence(second, offset, previous, *, lane="VCLOCK", pps=0, previous_pps=0, reseed=False, reject=False, **extra):
    rails = {
        name.lower(): dict(snapshot_ok=True, valid=True, observed_cycles=PERIOD,
                           previous_observed_cycles=PERIOD, residual_cycles=0)
        for name in raw_cycles.RAILS
    }
    rails["pps"].update(observed_cycles=PERIOD + pps, previous_observed_cycles=PERIOD + previous_pps,
                        residual_cycles=pps - previous_pps)
    rails[lane.lower()].update(
        valid=not reseed,
        observed_cycles=PERIOD + offset,
        previous_observed_cycles=0 if reseed else PERIOD + previous,
        residual_cycles=0 if reseed else offset - previous,
        **extra,
    )
    disposition = {"status": "ACCEPT"}
    if reject:
        disposition = {"status": "SCIENCE_EXCLUDE", "reason_name": "ALPHA_CYCLE_EXCURSION", "lane_mask": 2}
    payload = {
        "campaign": {"schema": "TEMPEST_FRAGMENT_V1", "disposition": disposition},
        "clocks": {"raw_cycles": rails},
        "gnss": {
            "clock": {"drift_ppb": 0},
            "discipline": {"freq_error_ppb": 0, "pps_timing_error_ns": 0, "phase_skip": 0,
                           "alarm": 0, "status": 0, "freq_mode_name": "FINE_LOCK"},
        },
    }
    return second, second, payload


def report(rows, *options):
    output = StringIO()
    with patch.object(raw_cycles, "iter_payloads", return_value=rows), redirect_stdout(output):
        raw_cycles.main(["raw_cycles", "OneHour1", "--pathology-only", *options])
    return output.getvalue()


class TestRawCyclesPathology(TestCase):
    def test_archive_burst_and_reseed(self):
        rows = [
            evidence(3741, 0, 0, pps=-1, previous_pps=-1),
            evidence(3742, 231, 0, previous_pps=-1),
            evidence(3743, -231, 231, reject=True),
            evidence(3744, 800, -231, pps=-1, reseed=True, reject=True),
            evidence(3745, -804, 800, previous_pps=-1, reject=True),
            evidence(3746, 0, -804, reseed=True, reject=True),
            evidence(3747, 4, 0, pps=1),
        ]
        out = report(rows)
        self.assertIn("displayed 5", out)
        for residual in ("+231", "-462", "+1031", "-1604", "+804"):
            self.assertIn("VCLOCK:RAW=" + residual, out)
        self.assertIn("VCLOCK-PPS=-231 | 2s_SUM=+0", out)
        self.assertIn("VCLOCK-PPS=-804 | 2s_SUM=-3", out)
        self.assertIn("VCLOCK:ENTRY=UNKNOWN", out)
        self.assertIn("ALPHA_CYCLE_EXCURSION lanes=VCLOCK", out)
        self.assertIn("VCLOCK:PREDICTOR_RESEED", out)
        self.assertNotIn("PREV_DIFF", out)
        self.assertNotIn("DELAYED_BY", out)
        self.assertNotIn("CNTR", out)
        self.assertIn("displayed 4", report(rows, "--pathology-gate", "500"))

    def test_same_delay_attribution_on_clock_lanes(self):
        for lane in ("VCLOCK", "OCXO1", "OCXO2"):
            with self.subTest(lane=lane):
                row = evidence(3742, 231, 0, lane=lane, residual_delay_valid=True,
                               residual_delay_cycles=228, residual_delay_by="PHOTODIODE",
                               delay_explains_residual=True, delay_status="ON_TIME")
                out = report([row], "--clock", lane)
                self.assertIn("BY=PHOTODIODE NORM=+3", out)
                self.assertIn("EXPLAINED", out)
                self.assertIn(lane + ":ENTRY=ON_TIME", out)
                self.assertNotIn("DELAYED_BY_PHOTODIODE", out)

    def test_service_is_event_context_and_never_names_owner(self):
        service = {"counter_low16": 2, "compare_low16": 65534, "target_low16": 65534,
                   "offset_ticks": 4, "entry_to_counter_cycles": 10,
                   "preempted_after_entry": True, "ch2_compare_pending": True}
        normal = dict(service, counter_low16=65535, offset_ticks=1, preempted_after_entry=False)
        out = report([evidence(3741, 0, 0, service=normal), evidence(3742, 231, 0, service=service)])
        self.assertIn("displayed 1", out)
        self.assertIn("VCLOCK:CNTR=2 COMP1=65534 TARGET=65534 OFFSET=+4ticks", out)
        self.assertIn("ENTRY_TO_READ=10cy PREEMPTED_AFTER_ENTRY=1 CH2_PENDING=1", out)
        self.assertNotIn("DELAYED_BY", out)

    def test_accepted_objection_and_sustained_hardware_offset(self):
        service = {"counter_low16": 101, "compare_low16": 100, "target_low16": 100,
                   "offset_ticks": 1, "entry_to_counter_cycles": 15,
                   "preempted_after_entry": False, "ch2_compare_pending": False}
        annotated = evidence(3742, 0, 0, service=service)
        annotated[2]["campaign"]["disposition"].update(reason_name="ALPHA_CYCLE_EXCURSION", lane_mask=2)
        late = evidence(3743, 0, 0, service=dict(service, counter_low16=104, offset_ticks=4))
        out = report([annotated, late])
        self.assertIn("displayed 2", out)
        self.assertIn("ACCEPT ALPHA_CYCLE_EXCURSION lanes=VCLOCK", out)
        self.assertIn("OFFSET=+1ticks", out)
        self.assertIn("OFFSET=+4ticks", out)
        self.assertNotIn("DELAYED_BY", out)
        self.assertIn("displayed 1", report([annotated, late], "--pathology-gate", "300"))
        prologue = dict(service, counter_low16=106, offset_ticks=6, entry_to_counter_cycles=225)
        self.assertIn("displayed 0", report([evidence(3744, 0, 0, service=prologue)]))

    def test_two_second_sum_never_crosses_a_gap(self):
        out = report([evidence(3742, 231, 0), evidence(3744, -231, 231)])
        self.assertIn("NON-ADJACENT GAP", out)
        self.assertNotIn("2s_SUM", out)
