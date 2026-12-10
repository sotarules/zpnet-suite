from unittest.mock import patch

# Suppress the terminal's PUBSUB listeners when importing its renderers.
with patch("threading.Thread.start"):
    from zpnet.metrics import readout_blocks as metrics


def test_live_shows_one_signed_row_per_ocxo():
    report = {"ocxo1_interval_ns": 999_999_998,
              "ocxo_mean_ns": {"8_hour": {"ocxo1": 1_000_000_001.5}},
              "stats": {"ocxo1": {"ppb_buckets": {"8_hour": -0.123456}},
                        "ocxo2": {"ppb_buckets": {"60_sec": 0.0, "10_min": 1.25}}}}
    header, one, two = [line.split() for line in metrics._ocxo_window_lines(report) if line]
    assert header == ["LIVE", "1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"]
    assert one == ["OCXO1", "-2.000000", "---", "---", "---", "-0.123456", "---"]
    assert two == ["OCXO2", "---", "+0.000000", "+1.250000", "---", "---", "---"]


def test_campaign_totals_share_the_endpoint_rows():
    saved = {"campaign": "Pinos", "start_ppb": {"ocxo1": 1.0}, "end_ppb": {"ocxo1": 2.0},
             "start_altitude_m": 10, "end_altitude_m": 15, "mean_ppb": {"ocxo1": 8.125},
             "ratio": {"gnss_ns": 10**9, "ocxo1_ns": 10**9+3, "ocxo2_ns": 10**9-4, "n": 1}}
    header, one, two = [s for s in metrics._clock_campaign_lines(saved) if s]
    assert "END PPB" in header and "END ALT" in header and "OCXO NS" in header
    assert "MEAN PPB" not in header and "+8.125000" not in one
    assert "Pinos" in " ".join((header, one, two))
    assert "+2.000000" in one and "+1.000000" in one and "+5 (+16)" in one
    assert one.split()[-4:] == ["1,000,000,003", "1,000,000,000", "1.000000003000000", "1"]
    assert two.split()[-4:] == ["999,999,996", "1,000,000,000", "0.999999996000000", "1"]
    live = {"gnss_altitude_m": 30, "stats": {"ocxo1": {"ppb_buckets": {"60_sec": -3.25}}}}
    header, one, two = [s for s in metrics._clock_campaign_lines(dict(saved, name="Next", ratio=None), live) if s]
    assert "LIVE PPB" in header and "-3.250000" in one and "+20 (+66)" in one
    assert one.split()[-4:] == two.split()[-4:] == ["---"] * 4


def test_campaign_temperature_footer_uses_stored_endpoint_and_target():
    thermal = {"start_c": 30.211, "current_c": 30.125, "delta_start_c": -.086,
               "target_c": 30.0, "tolerance_c": .1, "n": 4, "in_band_pct": 75.0,
               "mean_error_c": .066, "min_error_c": -.021, "max_error_c": .211,
               "sd_c": .1, "se_c": .05, "rms_error_c": .112}
    saved = {"campaign": "Pinos", "temperature_monitor": thermal}
    header, one, _, band, errors = metrics._clock_campaign_lines(saved)
    assert "START C" in header and "DELTA C" in header
    assert one.split()[2:4] == ["30.2110", "-0.0860"]
    assert "TARGET 30.0000 +/- 0.1000" in band and "N 4  IN BAND 75.00%" in band
    assert "MIN -0.0210  MAX +0.2110" in errors and "SE 0.0500" in errors
