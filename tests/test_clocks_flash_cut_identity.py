"""A hot campaign switch may commit between the processor's two master reads."""

from unittest import TestCase
from unittest.mock import Mock, patch

from zpnet.processes.clocks import core


class TestFlashCutIdentity(TestCase):
    def test_classification_at_both_master_reads(self):
        parent = {"campaign": "Closed1", "payload": {}}
        child = {"campaign": "HighLow1", "payload": {
            "flash_cut_from": "Closed1", "flash_cut_pending": True}}
        committed = {"campaign": "HighLow1", "payload": {"flash_cut_from": "Closed1"}}
        cases = [
            ("Closed1", parent, child, "retire"),       # Cut while processing.
            ("Closed1", child, child, "retire"),        # Cut before processing.
            ("HighLow1", child, child, "attach"),       # Child's first public row.
            ("Closed1", parent, committed, "block"),   # No pending cut.
            ("Other", child, child, "block"),          # Unrelated campaign.
        ]
        for name, first, second, action in cases:
            with self.subTest(name=name, first=first, second=second):
                count = 1 if name == "HighLow1" else 5234
                piece = {"state_sequence": 133, "payload": {"name": name,
                         "schema": "TEMPEST_FRAGMENT_V1", "state": "STARTED", "public_count": count}}
                queue = Mock()
                queue.get.side_effect = [piece, StopIteration]
                with (
                    patch.multiple(core, _fragment_queue=queue, _campaign_active=True, _flash_cut_pending=False),
                    patch.dict(core._diag, flash_cut_pre_cut_tail_retired=0),
                    patch.object(core, "_hard_failure_active", return_value=False),
                    patch.object(core, "_get_active_campaign", side_effect=[first, second]),
                    patch.object(core, "_signal_sync_candidate_if_needed", return_value=False),
                    patch.object(core, "_timebase_final_court_block") as block,
                    patch.object(core, "_note_pps_vclock_count", side_effect=StopIteration) as attach,
                ):
                    with self.assertRaises(StopIteration):
                        core._process_loop()
                    self.assertEqual(block.called, action == "block")
                    self.assertEqual(attach.called, action == "attach")
                    self.assertEqual(core._diag["flash_cut_pre_cut_tail_retired"], int(action == "retire"))
                    if action == "retire":
                        tail = core._diag["last_flash_cut_pre_cut_tail"]
                        self.assertEqual((tail["from"], tail["to"], tail["public_count"]),
                                         ("Closed1", "HighLow1", 5234))
