"""Campaign temperature ownership across START, restart and the phone readout."""

import json
import math
import os
from contextlib import nullcontext
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

import psycopg
from psycopg.rows import dict_row

from zpnet.processes.clocks import core as clocks
from zpnet.processes.photons import core as photons
from zpnet.processes.system import core as system
from zpnet.processes.system import temperature as system_temperature
from zpnet.shared import temperature_monitor as thermal
from zpnet.shared.temperature_monitor import live_temperature, new_campaign_temperature
from zpnet.stats import core as stats


class HeaterExchangeTest(TestCase):
    def setUp(self):
        self.reading = {"status": "OK", "sample_sequence": 42, "age_ms": 500,
                        "schema": "BME280_V1", "source": "PI.I2C1.BME280.0x77",
                        "sampled_at_monotonic_ms": 9500, "read_fail_count": 0,
                        "raw_temperature_c": 33.0, "temperature_c": 32.5}
        self.heater = {"schema": "PHOTONS_OPTICAL_HEATER_V1", "owner": "PI.PHOTONS",
                       "armed": True, "status": "HEATING", "relay_on": True,
                       "relay_state_ms": 5000, "target_c": 33.5}
        for p in (patch.dict(system_temperature._READINGS, receiver=self.reading,
                             rtd={"status": "RETIRED"}),
                  patch.dict(system_temperature._OBSERVED_AT, receiver=10.0),
                  patch.object(system_temperature, "_PI_HEATER", None),
                  patch.object(system, "_PI_FEATURES", {"PI": {}}),
                  patch.object(system, "_EXTERNAL_FEATURE_META", {}),
                  patch.object(system, "get_ssid", return_value=""),
                  patch.object(system, "get_cpu_temp_c", return_value=None)):
            self.enterContext(p)

    def exchange(self, observed_at):
        return system.THERMAL_COMMANDS["HEATER_EXCHANGE"](
            {"heater": self.heater, "observed_at": observed_at})

    def test_exchange_preserves_sample_age_and_expires_independently(self):
        with patch.object(system_temperature.time, "monotonic", return_value=11.0) as now:
            result = self.exchange(10.75)
            self.assertTrue(result["success"])
            self.assertEqual(result["payload"]["age_ms"], 1500)
            self.assertEqual(result["payload"]["source"], "PI.I2C1.BME280.0x77")
            self.assertNotIn("heater", self.exchange(11.0)["payload"])
            self.assertNotIn("heater", self.reading)
            self.assertFalse(self.exchange(10.5)["success"])
            self.assertFalse(self.exchange(12.0)["success"])
            now.return_value = 13.5
            for command in ("REPORT", "REPORT_METRICS"):
                context = system.COMMANDS[command](None)["payload"]
                pd = context["environment"]["pd"]
                self.assertEqual(pd["status"], "STALE")
                self.assertEqual(pd["heater"], self.heater)
                self.assertEqual(context["rtd"]["status"], "RETIRED")
            system_temperature._OBSERVED_AT["receiver"] = 14.0
            now.return_value = 14.1
            self.assertFalse(self.exchange(11.0)["success"])
            fresh = system_temperature.build_sensor_status("receiver")
            self.assertEqual(fresh["status"], "OK")
            self.assertNotIn("heater", fresh)

    def test_missing_pd_still_reports_pi_fault(self):
        system_temperature._READINGS["receiver"] = {"status": "UNAVAILABLE"}
        self.heater.pop("target_c")
        self.heater.update(status="PD_FAULT", armed=True, relay_on=False, target_c=33)
        with patch.object(system_temperature.time, "monotonic", return_value=15.0):
            self.assertEqual(self.exchange(15.0)["payload"]["status"], "UNAVAILABLE")
            self.assertEqual(system_temperature.build_sensor_status("receiver")["heater"], self.heater)

    def test_unknown_gpio_state_survives_rejected_owner(self):
        self.heater.pop("target_c")
        self.heater.update(status="GPIO_FAULT", armed=False, relay_on=None, relay_state_ms=None)
        original = self.heater.copy()
        with patch.object(system_temperature.time, "monotonic", return_value=11.0):
            self.assertTrue(self.exchange(10.5)["success"])
            self.heater.update(owner="TEENSY", relay_on=True)
            self.assertFalse(self.exchange(11.0)["success"])
            self.assertEqual(system_temperature.build_sensor_status("receiver")["heater"], original)

    def test_retired_rtd_cannot_block_pi_temperature_authority(self):
        from zpnet.shared.temperature import PI_TEMPERATURE_MODEL_ID, TEMPERATURE_MODEL_ID
        self.assertNotEqual(PI_TEMPERATURE_MODEL_ID, TEMPERATURE_MODEL_ID)
        with patch.object(system_temperature.time, "monotonic", return_value=11.0):
            self.assertTrue(self.exchange(10.75)["success"])
            context = system_temperature.build_temperature_context()
            self.assertEqual(context["temperature"]["model_id"], PI_TEMPERATURE_MODEL_ID)
            self.assertEqual(context["temperature"]["temperature_c"], 32.5)
            self.assertEqual(context["temperature"]["status"], "OK")
            self.assertEqual(context["rtd"]["status"], "RETIRED")
            self.assertNotIn("heater", context["rtd"])


class TemperatureIntegrationTest(TestCase):
    def test_old_target_config_and_campaign_stats_keep_their_identity(self):
        from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
        self.assertEqual(thermal.TemperatureTarget("PHOTONS").key, "PHOTONS_PD_TEMPERATURE_TARGET")
        self.assertEqual(thermal.TemperatureTarget("PHOTONS").settings()["target_c"], 29)
        old = new_campaign_temperature(31, {"target_c": 31, "tolerance_c": .5})
        settings = {"target_c": 33, "tolerance_c": .5, "source": OPTICAL_TEMPERATURE_SOURCE}
        live = live_temperature(33.1, settings)
        self.assertIsNone(photons._campaign_temperature_observation(old, live))
        new = new_campaign_temperature(33, settings)
        self.assertEqual(photons._campaign_temperature_observation(new, live), 33.1)
        self.assertEqual(thermal.next_campaign_temperature(new, 33.1)["source"], OPTICAL_TEMPERATURE_SOURCE)

    def test_live_pd_and_phone_do_not_use_retired_rtd(self):
        from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
        from zpnet.shared.display_format import optical_summary
        pd = {"status": "OK", "source": OPTICAL_TEMPERATURE_SOURCE, "age_ms": 100,
              "raw_temperature_c": 33.1, "temperature_c": 35.0,
              "heater": {"status": "HOLD", "relay_on": False, "target_c": 33}}
        timing = {"context_after_ingress_ms": 30, "round_trip_ms": 10}
        state = {"context_timing": timing, "environment": {"pd": pd}, "rtd": {"status": "RETIRED"}}
        self.assertEqual(photons._instantaneous_pd(state), 33.1)
        self.assertEqual(optical_summary(state)["sensor_label"], "BME PD")
        self.assertEqual(optical_summary(state)["current_c"], 33.1)
        self.assertEqual(optical_summary(None, fallback_pd=pd)["target_c"], 33)
        pd["status"] = "STALE"
        self.assertIsNone(photons._instantaneous_pd(state))
        self.assertIsNone(optical_summary(state)["current_c"])

    def test_lantern_freezes_raw_start_and_survives_restart_and_missing_final(self):
        frozen = {"target_c": 30.0, "tolerance_c": 0.125}
        changed = {"target_c": 29.0, "tolerance_c": 0.01}
        master = {"campaign": "Run", "campaign_id": 1, "started_at": "2026-12-10T00:00:00Z"}
        timing = {"context_after_ingress_ms": 30, "round_trip_ms": 10}
        predecessor = {"sequence": 10, "lap_60s_ns": 5150, "gnss": {},
                       "context_timing": timing,
                       "rtd": {"status": "OK", "age_ms": 100, "raw_temperature_c": 29.75,
                               "temperature_c": 28}}
        late = dict(predecessor, context_timing=dict(timing, context_after_ingress_ms=2000))
        self.assertIsNone(photons._instantaneous_rtd(late))
        firmware = {"schema": "LANTERN", "campaign": "Run", "start_after_sequence": 10,
                    "public_count": 1, "final": False, "stats": {}}
        row = {"temperature_monitor": live_temperature(30.125, changed),
               "lap_60s_ns": 5151, "gnss": {}}

        window = dict(master, temperature_monitor=new_campaign_temperature(None, frozen))
        with (patch.object(photons, "_active_campaign", window),
              patch.object(photons, "_closing_campaigns", []),
              patch.object(photons, "_latest_photons", predecessor)):
            first = photons._campaign_decoration_from_firmware(firmware, {}, row)
            campaign = first["temperature_monitor"]
            self.assertEqual((campaign["start_c"], campaign["delta_start_c"]), (29.75, 0.375))
            self.assertEqual((campaign["target_c"], campaign["in_band_n"], campaign["n"]), (30, 1, 1))
            self.assertEqual(row["temperature_monitor"]["status"], "HIGH")

            durable = dict(master, master_payload=dict(first, firmware_public_count=1))
            photons._rehydrate_pi_campaign(durable, source=None, live_report=None,
                                           allow_first_public_count_splice=True)
            second = photons._campaign_decoration_from_firmware(
                dict(firmware, public_count=2), {},
                dict(row, temperature_monitor=live_temperature(29.875, changed)))
            self.assertEqual(second["temperature_monitor"]["delta_start_c"], 0.125)
            final = photons._campaign_decoration_from_firmware(
                dict(firmware, public_count=3, final=True, stop_after_sequence=13), {},
                dict(row, temperature_monitor=live_temperature(None, changed)))
            closed = final["temperature_monitor"]
            self.assertEqual((closed["n"], closed["start_c"], closed["target_c"]), (2, 29.75, 30))
            self.assertIsNone(closed["delta_start_c"])
            self.assertEqual((closed["min_error_c"], closed["max_error_c"]), (-0.125, 0.125))
            self.assertEqual(closed["mean_error_c"], 0.0)
            self.assertAlmostEqual(closed["rms_error_c"], 0.125)
            self.assertAlmostEqual(closed["sd_c"], math.sqrt(2) * 0.125)
            self.assertAlmostEqual(closed["se_c"], 0.125)
            self.assertEqual(closed["in_band_pct"], 100.0)
            self.assertEqual(campaign["delta_start_c"], 0.375)

    def test_lantern_missing_predecessor_keeps_absolute_error_without_inventing_start(self):
        settings = {"target_c": 29.5, "tolerance_c": 0.1}
        window = {"campaign": "AfterGap", "campaign_id": 2, "started_at": "2026-12-10T00:00:00Z",
                  "temperature_monitor": new_campaign_temperature(None, settings)}
        firmware = {"schema": "LANTERN", "campaign": "AfterGap", "start_after_sequence": 10,
                    "public_count": 2, "final": False, "stats": {}}
        with (patch.object(photons, "_active_campaign", window),
              patch.object(photons, "_latest_photons", {"sequence": 9})):
            result = photons._campaign_decoration_from_firmware(
                firmware, {"update_count": 12, "second_history": []},
                {"temperature_monitor": live_temperature(30.0, settings)})
        observed = result["temperature_monitor"]
        self.assertIsNone(observed["start_c"])
        self.assertIsNone(observed["delta_start_c"])
        self.assertEqual((observed["n"], observed["mean_error_c"]), (1, 0.5))

    def test_tempest_committed_temperature_uses_raw_pi_and_survives_attachment_retry(self):
        settings = {"target_c": 30.0, "tolerance_c": 0.125}
        master = {"temperature_monitor": new_campaign_temperature(None, settings),
                  "start_temperature_c": 29.75}
        cur = Mock(rowcount=1)
        for count, raw_c, expected_n in ((1, 30.125, 1), (1, 30.125, 1), (2, None, 1)):
            cur.fetchone.return_value = {"id": 17, "payload": master}
            pi = {"status": "STALE" if raw_c is None else "OK",
                  "raw_temperature_c": raw_c, "temperature_c": 27.0,
                  "sampled_at_utc": "2026-12-10T00:00:01Z"}
            context = {"environment": {"pi": pi}}
            self.assertIsNone(clocks._bme_pi_temperature(context, "2026-12-09T23:59:50Z"))
            measured = clocks._bme_pi_temperature(context, "2026-12-10T00:00:01Z")
            self.assertEqual(measured, raw_c)
            state = {"sequence": 10 + count, "campaign": {"name": "ClockRun"},
                     "environment": {"pi": pi},
                     "temperature_monitor": live_temperature(measured, settings),
                     "clocks": {"dac_observation": None}}
            receipt, master_id = clocks._record_campaign_instruments(
                cur, campaign="ClockRun", detail_id=5 + count, state=state, public_count=count)
            self.assertEqual(master_id, 17)
            # The next transaction sees only the JSON that survived the last commit.
            master.update(json.loads(json.dumps(receipt)))
            monitor = receipt["temperature_monitor"]
            self.assertEqual((monitor["start_c"], monitor["n"], monitor["in_band_n"]),
                             (29.75, expected_n, 1))
            self.assertEqual(monitor["delta_start_c"], 0.375 if raw_c is not None else None)
            self.assertEqual(monitor["mean_error_c"], 0.125)

    def test_stats_distinguishes_live_targets_and_closed_campaign_endpoints(self):
        fresh = {"PHOTONS": 0.5, "CLOCKS": 1.0}
        photons_now = {"current_c": 29.08, "target_c": 29.0, "error_c": 0.08,
                       "status": "HIGH", "tolerance_c": 0.01}
        clocks_now = {"current_c": 30.0, "target_c": 30.0, "error_c": 0.0,
                      "status": "IN_BAND", "tolerance_c": 0.1}
        lantern = {"delta_start_c": -0.32, "target_c": 30.0, "n": 32}
        tempest = {"delta_start_c": 0.04, "target_c": 30.0, "n": 11}
        cache = Mock()
        cache.age_s.side_effect = fresh.get
        cache.get.side_effect = {
            "PHOTONS": {"temperature_monitor": photons_now,
                        "campaign": {"campaign": "Optics", "temperature_monitor": lantern}},
            "CLOCKS": {"temperature_monitor": clocks_now, "campaign": {
                "name": "Oscillators", "state": "STARTED", "temperature_monitor": tempest}},
        }.get
        closed = {"campaign": "Last", "temperature_monitor": {"delta_start_c": -0.1}}
        with (patch.object(stats.last_lantern, "get", return_value=closed),
              patch.object(stats.last_tempest, "get", return_value={"campaign": "Legacy"})):
            snap = stats.snapshot(cache)
            self.assertEqual(snap["photons_temperature"], photons_now)
            self.assertEqual(snap["clocks_temperature"], clocks_now)
            self.assertEqual(snap["lantern"]["temperature_monitor"], lantern)
            self.assertEqual(snap["tempest"]["temperature_monitor"], tempest)
            fresh.update(PHOTONS=20, CLOCKS=20)
            stale = stats.snapshot(cache)
            self.assertIsNone(stale["photons_temperature"])
            self.assertIsNone(stale["clocks_temperature"])
            self.assertFalse(stale["lantern"]["active"])
            self.assertEqual(stale["lantern"]["temperature_monitor"], closed["temperature_monitor"])
            self.assertIsNone(stale["tempest"]["temperature_monitor"])

    @skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "requires PostgreSQL")
    def test_target_commands_persist_each_instrument_independently(self):
        with psycopg.connect(os.environ["ZPNET_TEST_PG_DSN"], row_factory=dict_row) as conn:
            conn.execute("SET LOCAL search_path TO pg_temp")
            conn.execute("CREATE TEMP TABLE config (config_key text, payload jsonb)")
            with (patch.object(thermal, "open_db", return_value=nullcontext(conn)),
                  patch.object(photons, "_temperature_target", thermal.TemperatureTarget("PHOTONS")),
                  patch.object(clocks, "_temperature_target", thermal.TemperatureTarget("CLOCKS"))):
                for producer, target, tolerance in ((photons, "29.875", "0.012"), (clocks, "31", "0.20")):
                    response = producer.cmd_temperature_target({"target_c": target, "tolerance_c": tolerance})
                    self.assertTrue(response["success"])
                # A command can beat process startup's explicit target load.
                photons._temperature_target = thermal.TemperatureTarget("PHOTONS")
                self.assertTrue(photons.cmd_temperature_target({"target_c": "29.9375"})["success"])
                self.assertFalse(photons.cmd_temperature_target({"tolerance_c": "NaN"})["success"])
                self.assertEqual(photons.cmd_temperature_target({})["payload"]["tolerance_c"], 0.012)
                for instrument, target, tolerance in (("PHOTONS", 29.9375, 0.012), ("CLOCKS", 31, 0.2)):
                    resumed = thermal.TemperatureTarget(instrument)
                    resumed.load()
                    self.assertEqual(resumed.settings(), {"target_c": target, "tolerance_c": tolerance})
