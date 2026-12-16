"""Offline PHOTONS queue and rollback equivalence tests. No PostgreSQL or DAC."""
import copy
import json
import pickle
import time
import unittest
import zlib
from collections import deque
from unittest.mock import Mock

from zpnet.processes.photons import core
from zpnet.processes.photons.persistence_queue import PersistenceQueue


def minute(index, sealed_at):
    m = core._new_minute(index)
    rows = []
    for i in range(60):
        u = index * 60 + i + 1
        q = [(u * (137 + k) + k * 1000) % 1000000 for k in range(len(core.ROLLING_SENSORS))]
        core._minute_append(m, q, 0)
        rows.append([u, 0, *q])
    detail = json.dumps([list(core.ROLLING_SENSORS), rows], separators=(",", ":"))
    m.update(detail=detail, digest=core._minute_digest(detail), sealed_at=sealed_at)
    return core._minute_json(m)


def write(image):
    cur = Mock(rowcount=1)
    saved = copy.deepcopy(image)
    core._store_minute_edges(cur, saved)
    return saved, cur.execute.call_args_list


class Staging(unittest.TestCase):
    def test_ordered_seals_retry_and_legacy(self):
        q = PersistenceQueue()
        history = [{"index": 0, "slots": 30}]
        expected = []
        for update in (120, 121, 182, 183):
            if update in (120, 182):
                history.append(minute(len(history), update))
            image = dict(update_count=update, minutes=copy.deepcopy(history))
            expected.append(write(image))
            core._prepare_queued_minute_edges(image)
            self.assertEqual(sum("detail" in m for m in image["minutes"]),
                             int(update in (120, 182)))
            q.put_nowait(dict(photons={}, temperature_rolling_checkpoint=image))
            image["minutes"].clear()
        for reference in expected:
            queued = q.get_nowait()["temperature_rolling_checkpoint"]
            self.assertEqual(write(queued), reference)
            self.assertEqual(write(queued), reference)
        self.assertTrue(q.empty())

    def test_rollback_with_and_without_holes(self):
        self.assertIsNone(core._ppb_rollback_image(None))
        for holes in (False, True):
            r = core._ppb_checkpoint_new_runtime(reason="TEST")
            r["last_delta_signature"] = {"proof": {"a": [42]}}
            for lane in ("minute", "second"):
                r[lane + "_history"].append(core._ppb_zero_endpoint())
                if holes:
                    r[lane + "_slots"] = deque([None, core._ppb_zero_endpoint()], maxlen=3)
            original = copy.deepcopy(r)
            saved = core._ppb_rollback_image(r)
            self.assertEqual(saved, original)
            for name, value in r.items():
                if isinstance(value, deque):
                    self.assertEqual(value.maxlen, saved[name].maxlen)
                    value[-1]["sequence"] = 9
                    value.clear()
            r["last_delta_signature"]["proof"]["a"].append(99)
            self.assertEqual(saved, original)

    def test_queue_size(self):
        image = dict(update_count=64801,
                     minutes=[minute(i, (i + 1) * 60) for i in range(1080)])
        def pack():
            start = time.perf_counter()
            data = zlib.compress(pickle.dumps(image, protocol=pickle.HIGHEST_PROTOCOL), 1)
            return len(data), (time.perf_counter() - start) * 1000
        before = pack()
        core._prepare_queued_minute_edges(image)
        after = pack()
        self.assertLess(after[0], before[0])
        print("Synthetic minute history only: %d bytes %.1f ms -> %d bytes %.1f ms"
              % (*before, *after))


if __name__ == "__main__":
    unittest.main(verbosity=2)
