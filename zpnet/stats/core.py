"""HTTP and WebSocket service for the ZPNet field display."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import math
import os
from pathlib import Path
from socket import gethostname
from socketserver import TCPServer
import threading
import time

from zpnet.shared.photons_advisory import (
    advisory, nor12_control, q_revision_note, recovery_status, PHOTONS_RECOVERY_CONFIG_KEY,
)

from zpnet.shared.photons_voltage import Q_MODELS
from zpnet.processes.processes import create_pubsub_cache
from zpnet.shared.campaign_endpoints import last_lantern, last_tempest
from zpnet.shared.display_format import (
    altitude_text, optical_summary, photons_model_label, RtdDisplay, window_label,
)
from zpnet.stats import publisher
from zpnet.stats.display import display_model, photons_section


FONT = Path("/usr/share/fonts/truetype/3270/3270-Regular.ttf")
FEED_MAX_AGE_S = 4.0
_RTD_DISPLAY = {topic: RtdDisplay() for topic in ("CLOCKS", "PHOTONS")}


def field(payload, *keys):
    for key in keys:
        if not isinstance(payload, dict):
            return None
        payload = payload.get(key)
    return payload


def number(value, spec):
    if value is None:
        return None
    value = float(value)
    return format(value, spec) if math.isfinite(value) else None


def temperature(reading):
    if field(reading, "status") == "OK":
        return number(reading.get("temperature_c"), ".2f")
    return None


def fresh(cache, topic):
    age = cache.age_s(topic)
    row = cache.get(topic) if age is not None and age <= FEED_MAX_AGE_S else None
    return _RTD_DISPLAY[topic].project(row, age)


def difference(start, end):
    return end - start if start is not None and end is not None else None


def campaign_alt_delta(campaign, observation, active):
    end = field(observation, "gnss", "altitude_m") if active else campaign.get("end_altitude_m")
    return altitude_text(difference(campaign.get("start_altitude_m"), end), signed=True)


def ocxo_window_snapshot(clocks):
    stats = field(clocks, "clocks", "stats")
    return {
        window: {
            lane: number(field(stats, lane, "ppb_buckets", window), "+.6f")
            for lane in ("ocxo1", "ocxo2")
        }
        for window in ("60_sec", "10_min", "60_min", "8_hour", "24_hour")
    }


def tempest_snapshot(clocks):
    campaign = field(clocks, "campaign")
    active = field(campaign, "state") == "STARTED"
    if not active:
        campaign = last_tempest.get()
    if not campaign:
        return None
    ratio = campaign.get("ratio")
    window = campaign.get("ppb_bookend_window", "60_sec")
    result = {
        "name": campaign["name" if active else "campaign"],
        "active": active,
        "ppb_window": window_label(window),
        "n": f"{ratio['n']:,}" if ratio is not None else None,
        "delta_alt": campaign_alt_delta(campaign, clocks, active),
        "temperature_monitor": campaign.get("temperature_monitor"),
    }
    for lane in ("ocxo1", "ocxo2"):
        ppb = field(ratio, lane + "_ppb")
        start = field(campaign, "start_ppb", lane)
        end = (field(clocks, "clocks", "stats", lane, "ppb_buckets", window) if active
               else field(campaign, "end_ppb", lane))
        result[lane] = {"ppb": number(ppb, "+.6f"),
                        "delta_ppb": number(difference(field(campaign, "start_ratio_ppb", lane), ppb), "+.6f"),
                        "bookend_delta_ppb": number(difference(start, end), "+.6f")}
    return result


def lap_buckets(photons):
    residual = field(photons, "nor12r")
    return residual["lap_buckets"] if residual else field(photons, "photons", "stats", "lap_buckets")


def lantern_snapshot(photons):
    campaign = field(photons, "campaign")
    active = bool(campaign) and not campaign.get("final")
    if not campaign:
        campaign = last_lantern.get()
    if not campaign:
        return None
    window = campaign.get("lap_bookend_window") or "60_sec"
    bookend = field(lap_buckets(photons), window) if active else campaign.get("nor14_end")
    end = field(bookend, "mean_lap_ns") if active else campaign.get("end_lap_ns")
    # A rolling START may include observations preceding the campaign pin.
    # Comparing different revisions would attribute a change of model to the trip.
    pin = field(campaign, "nor14_pin", "revision")
    start_rev = field(campaign, "nor14_start", "applied_revision")
    end_rev = field(bookend, "applied_revision")
    note = q_revision_note(pin, start_rev, end_rev) if campaign.get("lap_model") in Q_MODELS else None
    applied = None
    if type(start_rev) is int and start_rev == end_rev and pin in (None, start_rev):
        applied = difference(field(campaign, "nor14_start", "applied_mean_lap_ns"),
                             field(bookend, "applied_mean_lap_ns"))
    return {"name": campaign["campaign"], "active": active,
            "delta_alt": campaign_alt_delta(campaign, photons, active),
            "temperature_monitor": campaign.get("temperature_monitor"),
            "lap_window": window_label(window),
            "lap_model": campaign.get("lap_model"),
            "pinned_revision": pin,
            "revision_note": note,
            "start_applied_revision": start_rev,
            "end_applied_revision": end_rev,
            "fixed_seconds": field(campaign, "nor14_population", "fixed_seconds"),
            "start_fixed_seconds": field(campaign, "nor14_start", "fixed_seconds"),
            "end_fixed_seconds": field(bookend, "fixed_seconds"),
            "applied_delta": number(applied, "+.6f"),
            "delta": number(difference(campaign.get("start_lap_ns"), end), "+.6f")}


_recovery = (0., "UNAVAILABLE")


def _watch_recovery():
    """Keep database latency off the web/relay and acquisition paths."""
    from zpnet.shared.db import open_db
    global _recovery
    while True:
        try:
            status = recovery_status(PHOTONS_RECOVERY_CONFIG_KEY, open_db)
        except Exception:
            status = "UNAVAILABLE"
        _recovery = (time.monotonic(), status)
        time.sleep(2)


def snapshot(cache):
    clocks = fresh(cache, "CLOCKS")
    photons = fresh(cache, "PHOTONS")
    # Both instruments carry the Pi's SYSTEM observation.
    tone, note = advisory(photons)
    stamp, recovery = _recovery
    facts = clocks if clocks is not None else photons
    system_time = field(clocks, "clocks", "system_time_utc") or field(facts, "published_at_utc")
    pd_out = field(photons, "photons", "pd_out")
    high1 = field(pd_out, "high1_mv")
    low1 = field(pd_out, "low1_mv")
    flight = field(photons, "photons", "race", "flight_ns") or {}
    normalization = field(photons, "photons", "voltage_normalization") or {}
    raw = normalization.get("raw_flight_ns") or field(photons, "measurement", "raw_flight_ns") or {}
    buckets = lap_buckets(photons)
    residual = field(photons, "nor12r")
    lap = residual["lap_ns"] if residual else flight.get("mean")
    adjustment = residual["adjustment_ns"] if residual else normalization.get("adjustment_ns")
    q = field(residual, "model") in Q_MODELS
    calibration = field(photons, "nor14_calibration")
    high = field(calibration, "high1")
    gate = field(calibration, "gate")
    optical = optical_summary(photons, field(clocks, "rtd"),
                              fallback_pd=field(clocks, "environment", "pd"))
    return {
        "system_time": system_time[11:19] if system_time else None,
        "altitude": altitude_text(field(facts, "gnss", "altitude_m")),
        "max31865": temperature(field(facts, "rtd")),
        "optical": optical,
        "bme_pi": temperature(field(facts, "environment", "pi")),
        "photons_temperature": field(photons, "temperature_monitor"),
        "clocks_temperature": field(clocks, "temperature_monitor"),
        "bme_pd": temperature(field(facts, "environment", "pd")),
        "bme_out": temperature(field(facts, "environment", "out")),
        "drv200_v": number(field(photons, "laser_dac", "commanded_dac_v"), ".3f"),
        "high1_mv": number(high1, ".3f"),
        "low1_mv": number(low1, ".3f"),
        "delta_mv": number(difference(low1, high1), ".3f"),
        "lap_sd_60s_ps": number(field(photons, "lap_scatter", "windows", "60_sec", "sd_ps"), ",.3f"),
        "photons_recoverable": recovery if time.monotonic()-stamp < 6 else "UNAVAILABLE",
        # Only this live observation knows the learning gate. The LANTERN
        # bookends below can belong to an earlier, completed campaign.
        "photons_mode": field(calibration, "mode"),
        "science_ready": field(photons, "science_ready", "status"),
        "photons_gate": field(gate, "reason"),
        "photons_dwell_s": field(gate, "dwell_s"),
        "photons_required_s": field(gate, "required_s"),
        "photons_cal_status": field(calibration, "status"),
        "photons_pairs": field(photons, "nor14_alpha", "n"),
        "lap_q": number(field(residual, "q"), ".6f"),
        "lap_high1_mv": number(field(residual, "high1_mv"), ".3f"),
        "lap_crossover": field(residual, "crossover"),
        "lap_quality": field(residual, "quality"),
        "lap_b_ps": number(1000*residual["b_ns"], "+.2f") if q and "b_ns" in residual else None,
        "lap_weight_sd": number(field(calibration, "weight_sd"), ".6f") if q else None,
        "norm_advisory": note, "norm_tone": tone,
        "lap_model": (residual.get("model", "NOR12R") if residual else "NOR12 (RAW)" if nor12_control(photons)
                      else photons_model_label(normalization.get("model_id"))),
        "lap_1s": number(lap, ",.6f") if q or flight.get("n", 0) > 0 else None,
        "lap_raw_1s": number(raw.get("mean"), ",.6f") if raw.get("n", 0) > 0 else None,
        "lap_adj_1s": number(adjustment, "+.6f") if q or flight.get("n", 0) > 0 else None,
        "lap_high1_1s": number(field(high, "lap_ns"), ",.6f"),
        "lap_high1_status": field(high, "status"),
        "lap_source": field(residual, "source"),
        "lap_reason": field(residual, "reason"),
        "lap_weight": number(field(residual, "fall_weight"), ".6f"),
        "lap_revision": field(residual, "revision"),
        "lap_revision_notes": {
            key: q_revision_note(field(photons, "campaign", "nor14_pin", "revision"),
                                 field(buckets, key, "applied_revision"))
            for key in ("60_sec", "10_min", "60_min")} if q else None,
        "lap_fixed_seconds": {key: field(buckets, key, "fixed_seconds")
                              for key in ("60_sec", "10_min", "60_min")} if q else None,
        "lap_60s": number(field(buckets, "60_sec", "mean_lap_ns"), ",.6f"),
        "lap": number(field(buckets, "10_min", "mean_lap_ns"), ",.6f"),
        "lap_1h": number(field(buckets, "60_min", "mean_lap_ns"), ",.6f"),
        "lantern": lantern_snapshot(photons),
        "tempest": tempest_snapshot(clocks),
        "ocxo_ppb": ocxo_window_snapshot(clocks),
        "clocks_live": clocks is not None,
        "photons_live": photons is not None,
    }


def _run_relay(read_frame):
    # Keep the phone's HTTP service independent of WebSocket startup.
    import asyncio
    from zpnet.stats.relay import serve
    asyncio.run(serve(read_frame))


class PhoneServer(ThreadingHTTPServer):
    def server_bind(self):
        # HTTPServer normally looks up our FQDN here. A hotspot with no upstream
        # DNS must not delay the listener, and no response needs that name.
        TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]


def phone_server(address, font_path, read_snapshot, read_frame):
    """One same-origin phone page and feed, also used by the local Dashboard."""
    assets = {
        "/": ("text/html; charset=utf-8", Path(__file__).with_name("index.html").read_bytes()),
    }
    try:
        assets["/3270.ttf"] = ("font/ttf", font_path.read_bytes())
    except OSError as exc:
        logging.warning("STATS using the phone's monospace font: %s", exc)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.partition("?")[0]
            if path == "/display.json":
                content_type = "application/json"
                body = json.dumps(display_model(read_snapshot()), ensure_ascii=False,
                                  separators=(",", ":")).encode()
            elif path == "/stats.json":
                content_type = "application/json"
                body = read_frame().encode()
            elif path in assets:
                content_type, body = assets[path]
            else:
                self.send_error(404)
                return

            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=86400" if path == "/3270.ttf" else "no-store")
            try:
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                # Tab suspended or Wi-Fi dropped while sending this snapshot.
                self.close_connection = True

        def log_request(self, code="-", size="-"):
            if self.path not in ("/stats.json", "/display.json") or code != 200:
                super().log_request(code, size)

    return PhoneServer(address, Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind address (default: all IPv4 interfaces)")
    parser.add_argument("--port", type=int, default=8080, help="Local phone and Dashboard port (default: 8080)")
    parser.add_argument("--font", type=Path, default=FONT, help="IBM 3270 Regular TTF")
    parser.add_argument("--publish-token-file", type=Path,
                        default=os.environ.get("ZPNET_STATS_TOKEN_FILE") or None,
                        help="Opt in to Mule Corpus with a token file (or ZPNET_STATS_TOKEN_FILE)")
    args = parser.parse_args()

    cache = create_pubsub_cache("CLOCKS", "PHOTONS")

    def read_snapshot():
        return snapshot(cache)

    def read_frame():
        frame = read_snapshot()
        # The original WebSocket client consumes /stats, not /display.json.
        frame["photons_panel"] = photons_section(frame)
        return json.dumps(frame)

    with phone_server((args.host, args.port), args.font, read_snapshot, read_frame) as server:
        threading.Thread(target=_watch_recovery, name="stats-recovery", daemon=True).start()
        threading.Thread(target=_run_relay, args=(read_frame,),
                         name="stats-websocket", daemon=True).start()
        if args.publish_token_file:
            # Neither network selection nor the old reverse forward gates STATS.
            threading.Thread(target=publisher.run, args=(read_snapshot, args.publish_token_file),
                             name="stats-publisher", daemon=True).start()
        print(f"ZPNet STATS listening on {args.host}:{server.server_port}", flush=True)
        if args.host == "0.0.0.0":
            host = gethostname().split(".")[0]
            print(f"ZPNet local phone: http://{host}.local:{server.server_port}/", flush=True)
        server.serve_forever()
