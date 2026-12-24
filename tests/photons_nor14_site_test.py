"""zt photons_nor14_site_test — no hardware, network, or database."""
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons.nor14_site import evidence


SITE = dict(latitude=34., longitude=-119.)


def add_navigation(row, seq, latitude=34., longitude=-119., speed_knots=0.):
    fix = datetime(2026, 12, 19, 12, tzinfo=timezone.utc) + timedelta(seconds=seq)
    target = fix + timedelta(seconds=1)
    row["gnss"] = dict(next_utc=target.strftime("%Y-%m-%dT%H:%M:%SZ"), time_valid=True, pps_valid=True,
        announcement=dict(source_fresh=True, matched_target_utc=True, source_age_s=.7),
        integrity=dict(pos_mode="NAV", traim="OK"), discipline=dict(freq_mode_name="FINE_LOCK", alarm=0),
        navigation=dict(fix_utc=fix.strftime("%Y-%m-%dT%H:%M:%SZ"), latitude_deg=latitude,
                        longitude_deg=longitude, speed_knots=speed_knots,
                        satellites=22, hdop=.6, oldest_age_s=.6))
    row.setdefault("context_timing", {}).update(context_after_ingress_ms=10., round_trip_ms=5.,
                                                context_at_utc=target.isoformat())
    return row


class SiteTest(unittest.TestCase):
    def test_horizontal_distance_and_speed(self):
        a = evidence(add_navigation({}, 0), SITE)
        self.assertEqual(a["reason"], "PARKED")
        self.assertEqual(a["distance_m"], 0.)
        b = evidence(add_navigation({}, 1, latitude=34.00026, speed_knots=.43), SITE)
        self.assertEqual(b["fix_second"], a["fix_second"]+1)
        self.assertEqual(b["reason"], "PARKED")
        self.assertAlmostEqual(b["distance_m"], 28.91, places=1)
        self.assertEqual(evidence(add_navigation({}, 2, speed_knots=.44), SITE)["reason"], "MOVING")
        self.assertEqual(evidence(add_navigation({}, 2, longitude=-119.0011), SITE)["reason"], "AWAY")
        self.assertEqual(evidence(add_navigation({}, 2), None)["reason"], "NO_SITE")

    def test_peninsula_radius(self):
        for meters, reason in ((60.52, "PARKED"), (99.99, "PARKED"), (100.01, "AWAY")):
            with self.subTest(meters=meters):
                latitude = SITE["latitude"] + math.degrees(meters / 6_371_000)
                result = evidence(add_navigation({}, 0, latitude=latitude), SITE)
                self.assertEqual(result["distance_m"], meters)
                self.assertEqual(result["reason"], reason)

    def test_every_required_witness(self):
        for field, value in [
            ("announcement.source_fresh", False), ("announcement.matched_target_utc", False),
            ("announcement.source_age_s", 2.5), ("navigation.oldest_age_s", 5.),
            ("navigation.fix_utc", "2026-12-19T11:59:57Z"), ("navigation.speed_knots", None),
            ("navigation.speed_knots", -1.), ("navigation.speed_knots", float("nan")),
            ("navigation.hdop", 1.51), ("navigation.satellites", 11), ("navigation.latitude_deg", None),
            ("integrity.pos_mode", "TO"), ("integrity.traim", "ALARM"),
            ("discipline.freq_mode_name", "HOLDOVER"), ("discipline.alarm", 1)]:
            with self.subTest(field=field, value=value):
                row = add_navigation({}, 0)
                block, key = field.split(".")
                row["gnss"][block][key] = value
                self.assertNotEqual(evidence(row, SITE)["reason"], "PARKED")
        row = add_navigation({}, 0)
        row["location"] = dict(requested_mode="TO", current_location="Peninsula")
        self.assertEqual(evidence(row, SITE)["reason"], "NOT_NAV")
        row["context_timing"]["context_after_ingress_ms"] = 2000.
        self.assertEqual(evidence(row, SITE)["reason"], "STALE_FIX")
        del row["gnss"]["navigation"]
        self.assertEqual(evidence(row, SITE)["reason"], "NO_FIX")


class ReceiverTest(unittest.TestCase):
    def setUp(self):
        from zpnet.processes.gnss import core
        self.g = core
        for target, replacement in (("GNSS", core.GnssState()), ("publish_sentence", lambda s: None),
                                    ("log_gnss", lambda s: None)):
            change = patch.object(core, target, replacement)
            change.start()
            self.addCleanup(change.stop)
        self.rmc = "GNRMC,120000.00,A,3400.000,N,11900.000,W,0.0,,191226,,,A"
        self.gns = "GNGNS,120000.00,3400.000,N,11900.000,W,AAA,23,0.5,4.2,0.0,,"
        self.cry = "PERDCRY,TPS3,0,0,0,0,0,0,0,0,0,"
        self.crz = "PERDCRZ,TPS4,3,0,00,00,0,0,0,1,2,"
        for body in (self.rmc, self.gns, self.cry, self.crz):
            self.feed(body)

    def feed(self, body):
        self.g.ingest_line("$"+body+"*"+self.g.nmea_checksum(body))

    def test_receiver_to_publication(self):
        with patch.object(self.g, "publish") as pub:
            self.feed("PERDCRW,TPS1,20261219120001,2,0,18,18,2,0,3100")
        message = pub.call_args.args[1]
        row = add_navigation({}, 0)
        self.assertNotIn("raw", message["receiver"])
        row["gnss"].update(message["receiver"], next_utc=message["next_utc"],
                           time_valid=message["time_valid"])
        self.assertEqual(evidence(row, SITE)["reason"], "PARKED")
        self.feed(self.rmc.replace(",0.0,", ",1.0,"))
        self.assertEqual(self.g.get_gnss_payload(None)["navigation"]["speed_knots"], 1.)

    def test_gps_pps_with_utc_time_carries_navigation_for_parking(self):
        # Field trace with GPS pulse timing and a leap-second-corrected UTC date.
        line = "$PERDCRW,TPS1,20261223230732,2,00000000000000,+18,+00,1,-0023.970,+5508*19"
        self.feed(self.rmc.replace("120000", "230732").replace("191226", "231226"))
        self.feed(self.gns.replace("120000", "230732"))
        with patch.object(self.g, "publish") as pub:
            self.g.ingest_line(line)
            message = pub.call_args.args[1]
            self.assertEqual((message["time_status"], message["pps_sync"]), ("LS_FIX", "GPS"))
            self.assertEqual(message["next_utc"], "2026-12-23T23:07:32Z")
            row = add_navigation({}, 0)
            row["gnss"] = dict(message["receiver"], next_utc=message["next_utc"],
                               time_valid=message["time_valid"], announcement=row["gnss"]["announcement"])
            row["context_timing"]["context_at_utc"] = message["next_utc"]
            self.assertEqual(evidence(row, SITE)["reason"], "PARKED")
            for status in ("0", "1"):
                self.feed(line[1:-3].replace(",2,00000000000000", f",{status},00000000000000"))
                self.assertNotIn("navigation", pub.call_args.args[1]["receiver"])
            self.g.ingest_line(line[:-2] + "00")
            self.assertNotIn("navigation", pub.call_args.args[1]["receiver"])

    def test_only_a_complete_utc_tps1_can_publish_navigation(self):
        good = "PERDCRW,TPS1,20261219120001,2,00000000000000,+18,+00,2,+00002.910,+3100"
        fields = good.split(",")
        invalid = [(i, "") for i in range(2, 10)] + [
            (1, "TPS2"), (2, "20260230120001"), (2, "20261219250001"),
            (2, "20261219120001x"), (3, "0"), (3, "1"),
            (7, "0"), (7, "6"), (8, "nan"), (9, "bad")]
        with patch.object(self.g, "publish") as pub, patch.object(self.g.logging, "warning"):
            for i, value in invalid:
                with self.subTest(field=i, value=value):
                    self.feed(good)
                    self.assertIn("navigation", pub.call_args.args[1]["receiver"])
                    self.feed(",".join(fields[:i] + [value] + fields[i+1:]))
                    message = pub.call_args.args[1]
                    self.assertNotIn("navigation", message["receiver"])
                    self.assertIn("discipline", message["receiver"])
            self.g.ingest_line("$" + good + "*XX")
            self.assertNotIn("navigation", pub.call_args.args[1]["receiver"])
            self.feed(good)
            self.assertIn("navigation", pub.call_args.args[1]["receiver"])

    def test_no_stale_navigation_after_bad_line(self):
        for body in [self.rmc.replace(",A,", ",V,"), self.rmc.replace(",0.0,", ",,"),
                     self.gns.replace("AAA", "NNN"), self.gns.replace("120000", "115959"),
                     self.gns.replace(",0.5,", ",,")]:
            with self.subTest(body=body):
                self.feed(body)
                self.assertNotIn("navigation", self.g.get_gnss_payload(None))
                self.feed(self.rmc)
                self.feed(self.gns)
        for body in (self.rmc, self.gns, self.crz, self.cry):
            self.g.ingest_line("$"+body+"*XX")
            self.assertNotIn("navigation", self.g.get_gnss_payload(None))
            self.feed(body)
            self.assertIn("navigation", self.g.get_gnss_payload(None))

    def test_fresh_rmc_cannot_refresh_stale_quality(self):
        self.g.GNSS.tps3_rx -= 6
        self.feed(self.rmc)
        nav = self.g.get_gnss_payload(None)["navigation"]
        self.assertGreaterEqual(nav["oldest_age_s"], 6)
        row = add_navigation({}, 0)
        row["gnss"]["navigation"] = json.loads(json.dumps(nav, allow_nan=False))
        self.assertEqual(evidence(row, SITE)["reason"], "STALE_FIX")


if __name__ == "__main__":
    unittest.main(verbosity=2)
