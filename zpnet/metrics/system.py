"""Read-only SYSTEM panel. All inputs come from the existing Metrics caches."""

from zpnet.metrics.nor14 import PanelLine, _columns


# Addresses repeat on the two buses. Fix the order even during an I2C outage.
_RAILS = (
    (1, "0x44", "BATTERY"), (1, "0x40", "3.3V RAIL"), (1, "0x41", "5V RAIL"),
    (2, "0x40", "PI"), (2, "0x45", "TEENSY"),
    (2, "0x44", "OCXO1"), (2, "0x41", "OCXO2"),
)

# Same eight Teensy indicators as the former CLOCKS grid, beside the Pi
# feature leaves from SYSTEM. Missing testimony never lights a green lamp.
_BANKS = (
    ("PI / PLATFORM", (
        ("HOST", "SYSTEM.HOST"), ("POWER", "SYSTEM.POWER"),
        ("NETWORK", "SYSTEM.NETWORK"), ("POSTGRES", "SYSTEM.POSTGRES"))),
    ("PI / SENSORS", (
        ("BME PI", "SYSTEM.BME280_PI"), ("BME PD", "SYSTEM.BME280_PD"),
        ("BME OUT", "SYSTEM.BME280_OUT"), ("RTD", "SYSTEM.RTD"))),
    ("PI / SERVICE", (
        ("ENVIRONMENT", "SYSTEM.ENVIRONMENT"), ("TEMPERATURE", "SYSTEM.TEMPERATURE"),
        ("GNSS", "GNSS.REPORT"), ("TEENSY RPC", "PUBSUB.TEENSY_RPC"))),
    ("TEENSY / IRQ", (
        ("OBS_EDGE", "INTERRUPT.OBSERVED_EDGE_AUTHORITY"),
        ("QTIMER_CNT", "INTERRUPT.QTIMER_COUNTER_CUSTODY"),
        ("CTR32_LINE", "INTERRUPT.COUNTER32_LINEAGE"),
        ("PPS/V_AUTH", "INTERRUPT.PPS_VCLOCK_AUTHORITY"))),
    ("TEENSY / CLOCKS", (
        ("ALPHA_EPOCH", "CLOCKS.ALPHA_EPOCH"), ("DWT_CAL", "CLOCKS.DWT_CALIBRATION"),
        ("STATIC_PRED", "CLOCKS.STATIC_PREDICTION"), ("OCXO_ORIGIN", "CLOCKS.OCXO_PUBLIC_ORIGIN"))),
)


def _num(value, fmt=".2f"):
    return "---" if value is None else format(value, fmt)


def _tone(state):
    if state in ("OK", "NOMINAL", "CLEAR", "STRONG", "FINE_LOCK"):
        return "many"
    if state in ("FAULT", "FAIL", "ANOMALY", "DOWN", "ACTIVE", "INVALID"):
        return "error"
    return "dim" if state in ("---", "RETIRED") else "warning"


def _heading(title, width, note="", tone="dim"):
    title += " "
    if note:
        note = " " + note
    return PanelLine(("title", title), ("dim", "─" * (width - len(title) - len(note))), (tone, note))


def _meter(value, scale, width):
    """Compare magnitudes in half-cell steps. A missing observation has no bar."""
    if value is None:
        return [(None, " " * width)]
    steps = round(min(1, abs(value) / scale) * width * 2) if scale else 0
    whole, fraction = divmod(steps, 2)
    ink = "■" * whole + ("▪" if fraction else "")
    return [("estimate", ink), ("dim", "·" * (width - len(ink)))]


def _power(power, width):
    health = power.get("health_state") or "---"
    lines = [_heading("POWER  /  INA260", width, health, _tone(health))]
    rails = []
    for bus, addr, label in _RAILS:
        rail = (power.get(f"i2c-{bus}") or {}).get(addr) or {}
        if rail.get("stale"):
            state = "STALE"
        elif rail.get("read_ok") is False:
            state = "FAIL"
        else:
            state = "OK" if rail.get("read_ok") else "---"
        rails.append((label, f"{bus}/{addr[2:]}", state, rail if state == "OK" else {}))

    # The battery input overlaps the downstream loads. Compare measured watts
    # on one scale, without adding the loads or estimating a state of charge.
    peak = max(abs(r.get("watts") or 0) for _, _, _, r in rails)
    bus_width = 6 if width >= 55 else 0
    nominal_width = 7 if width >= 66 else 0
    bar_width = width - bus_width - nominal_width - 42 if width >= 49 else 0

    def fields(label, address, volts, current, watts, nominal):
        bus = f" {address:>5}" if bus_width else ""
        ref = f" {nominal:>6}" if nominal_width else ""
        return f"{label:<9}{bus} {volts:>7} {current:>9} {watts:>6}{ref}"

    header = fields("DOMAIN", "I2C", "V", "mA", "W", "NOM V")
    if bar_width:
        header += "  " + "REL W".center(bar_width)
    lines.append(PanelLine(("dim", header + "  READ")))
    for label, address, state, rail in rails:
        # SYSTEM's historical "amps" key is signed milliamps, already scaled.
        watts = rail.get("watts")
        reading = fields(label, address, _num(rail.get("volts"), ".3f"),
                         _num(rail.get("amps")), _num(watts), _num(rail.get("ideal_voltage_v"), ".1f"))
        bar = [(None, "  "), *_meter(watts, peak, bar_width)] if bar_width else []
        lines.append(PanelLine(("title" if label == "BATTERY" else None, reading),
                               *bar, (_tone(state), f" {state:>5}")))
    return lines


def _thermal(snapshot, teensy, width):
    env = snapshot.get("environment") or {}
    lines = [_heading("TEMPERATURES", width, "BME280 / PT1000")]
    rows = [("BME PD", env.get("pd")), ("BME PI", env.get("pi")),
            ("BME OUT", env.get("out")), ("MAX31865", snapshot.get("rtd"))]
    raw = {}
    humidity = width >= 52
    count = width >= 56
    age = width >= 66
    header = f"{'SENSOR':<8} {'RAW °C':>9} {'MEAN °C':>9}"
    header += ("   N" if count else "") + ("    RH %       hPa" if humidity else "")
    header += "   AGE ms" if age else ""
    lines.append(PanelLine(("dim", header + " STATE")))
    for label, reading in rows:
        sensor = reading or {}
        state = sensor.get("status") or "---"
        if state == "OK" and (sensor.get("stale") or sensor.get("read_ok") is False):
            state = "STALE"
        if state != "OK":
            sensor = {}
        raw[label] = sensor.get("raw_temperature_c")
        fields = f"{label:<8} {_num(raw[label], '.4f'):>9} {_num(sensor.get('temperature_c'), '.4f'):>9}"
        if count:
            fields += f" {_num((sensor.get('smoothing') or {}).get('sample_count'), 'd'):>3}"
        if humidity:
            fields += f" {_num(sensor.get('humidity_pct')):>7} {_num(sensor.get('pressure_hpa')):>9}"
        if age:
            fields += f" {_num(sensor.get('age_ms'), '.0f'):>8}"
        tag = {"INITIALIZING": "INIT", "UNAVAILABLE": "N/A", "RETIRED": "OFF"}.get(state, state)
        lines.append(PanelLine((None, fields), (_tone(state), " " + tag[:5])))

    def rise(label):
        a, b = raw[label], raw["BME OUT"]
        return "---" if a is None or b is None else f"{a - b:+.3f}°C"

    pi = (snapshot.get("pi") or {}).get("cpu_temp_c")
    gnss = _receiver(snapshot).get("temperature_c")

    def degrees(value, fmt=".1f"):
        return "---" if value is None else format(value, fmt) + "°C"

    lines.extend(["", PanelLine(("dim", "RAW Δ    "), ("estimate", f"PD−OUT  {rise('BME PD')}"),
                                (None, f"     PI−OUT  {rise('BME PI')}")),
                  f"PI CPU  {degrees(pi)}    TEENSY CPU  {degrees(teensy.get('cpu_temp_c'))}"
                  f"    GNSS  {degrees(gnss, '.2f')}"])
    return lines


def _limits(pi, width):
    cells = []
    for label, key in (("UNDERVOLT", "undervolted"), ("THROTTLE", "throttled"),
                       ("FREQ CAP", "frequency_capped"), ("TEMP LIMIT", "soft_temp_limited")):
        flags = pi.get("undervoltage_flags" if key == "undervolted" else "throttling") or {}
        now, past = flags.get("currently_" + key), flags.get("previously_" + key)
        if now is None:
            state = "---"
        elif now:
            state = "ACTIVE"
        elif past:
            state = "PAST"
        else:
            state = "CLEAR" if past is False else "---"
        cells.append([("dim", label.ljust(12)), (_tone(state), state.ljust(width // 2 - 12))])
    return [PanelLine(*cells[0], *cells[1]), PanelLine(*cells[2], *cells[3])]


def _host(pi, width):
    health = pi.get("health_state") or "---"
    lines = [_heading("RASPBERRY PI", width, health, _tone(health))]
    load = "    ".join(f"{unit}m  {_num(pi.get(f'load_{unit}m'))}" for unit in (1, 5, 15))
    lines.append(PanelLine(("dim", "LOAD    "), (None, load)))
    for label, key, free, unit in (("RAM", "memory", "available_mb", "MB avail"),
                                   ("DISK", "disk", "free_gb", "GB free")):
        item = pi.get(key) or {}
        pct = item.get("percent")
        lines.append(PanelLine(("dim", f"{label:<6}"), (None, f"{_num(pct, '.1f'):>5}%  "),
                               *_meter(pct, 100, max(3, width - 35)),
                               (None, f"  {_num(item.get(free), ',.1f'):>10} {unit}")))
    return [*lines, *_limits(pi, width)]


def _receiver(snapshot):
    gnss = snapshot.get("gnss") or {}
    return {} if (gnss.get("announcement") or {}).get("source_fresh") is False else gnss


def _links(snapshot, width):
    gnss, net = _receiver(snapshot), snapshot.get("network") or {}
    integrity, disc = gnss.get("integrity") or {}, gnss.get("discipline") or {}
    lock = gnss.get("lock_quality") or "---"
    mode = disc.get("freq_mode_name") or "---"
    pos = integrity.get("pos_mode") or (snapshot.get("location") or {}).get("receiver_mode") or "---"
    lines = [_heading("GNSS  /  GF-8802", width, mode, _tone(mode))]
    if not gnss:
        lines.extend([PanelLine(("warning", "Waiting for a fresh GNSS announcement")), ""])
    else:
        pps = {True: "OK", False: "INVALID"}.get(gnss.get("pps_valid"), "---")
        traim = integrity.get("traim") or "---"
        lines.extend([
            PanelLine((None, f"{pos}   "), (_tone(lock), lock),
                      (None, f"   SAT {gnss.get('satellites', '---')}   HDOP {_num(gnss.get('hdop'))}   TRAIM "),
                      (_tone(traim), traim)),
            PanelLine((None, "PPS "), (_tone(pps), pps),
                      (None, f"   ERR {_num(disc.get('pps_timing_error_ns'), '+.0f')} ns"
                             f"   DRIFT {_num(gnss.get('clock_drift_ppb'), '+.3f')} ppb")),
        ])
    link = net.get("network_status") or "---"
    ssid = net.get("ssid") or "---"
    ip = net.get("local_ip") or "---"
    ping = _num(net.get("ping_ms"))
    lines.extend([_heading("NETWORK", width, link, _tone(link)),
                  f"{ssid[:max(8, width - len(ip) - len(ping) - 16)]}   {ip}   PING {ping} ms",
                  f"DOWN  {_num(net.get('download_mbps'))} Mbps    UP  {_num(net.get('upload_mbps'))} Mbps"])
    return lines


def _features(features, width):
    columns = min(5, max(1, (width + 3) // 23))
    size = (width - 3 * (columns - 1)) // columns
    banks, readings = [], {"PI": [], "TEENSY": []}
    for heading, leaves in _BANKS:
        owner = heading.split()[0]
        bank = [PanelLine(("estimate", heading.ljust(size)))]
        for label, path in leaves:
            group, key = path.split(".")
            state = ((features.get(owner) or {}).get(group) or {}).get(key) or "---"
            readings[owner].append(state)
            state = {"INITIALIZING": "INIT", "DOWN": "ANOMALY"}.get(state, state)
            bank.append(PanelLine((None, label.ljust(size - 8)), (_tone(state), state.rjust(8))))
        banks.append(bank)
    lines = []
    for start in range(0, len(banks), columns):
        group = banks[start:start + columns]
        row = group[0]
        for bank in group[1:]:
            row = _columns(row, bank, width, gap=3)
        lines.extend(row)
    return readings, lines


def render(snapshot, teensy, width, notice=""):
    width = min(width, 156)
    if not snapshot:
        return [PanelLine(("active", "SYSTEM "), ("warning", "  Waiting for SYSTEM telemetry"))]
    pi = snapshot.get("pi") or {}
    uptime = pi.get("uptime_s")
    up = "---"
    if uptime is not None:
        hours, rem = divmod(int(uptime), 3600)
        up = f"{hours:02}:{rem // 60:02}:{rem % 60:02}"
    readings, banks = _features(snapshot.get("features") or {}, width)
    name = (pi.get("device_name") or "PI").upper()
    heading = [("active", "SYSTEM "), ("title", f"  {name}   UP {up}")]
    if notice:
        heading.append(("warning", "    " + notice))
    else:
        heading.append(("dim", "     FEATURES  "))
        for machine, states in readings.items():
            n = states.count("NOMINAL")
            score = f"{n}/{len(states)}" if any(s != "---" for s in states) else "---"
            tone = "many" if n == len(states) else "warning"
            if "ANOMALY" in states or "DOWN" in states:
                tone = "error"
            heading.append((tone, f"{machine} {score}   "))
    selection = (snapshot.get("location") or {}).get("selection")
    if selection and width >= 116:
        heading.extend([("dim", "   SITE  "), ("title", selection[:16])])
    utc = _receiver(snapshot).get("time")
    if utc and width >= 100:
        stamp = f"NEXT PPS  {utc} UTC"
        room = width - sum(len(s) for _, s in heading)
        if room >= len(stamp) + 2:
            heading.append(("estimate", stamp.rjust(room)))
    gap = 4
    size = (width - gap) // 2 if width >= 116 else width
    power = _power(snapshot.get("power") or {}, size)
    temperatures = _thermal(snapshot, teensy, size)
    host, links = _host(pi, size), _links(snapshot, size)
    return [
        PanelLine(*heading), "",
        *_columns(power, temperatures, width, gap), "",
        *_columns(host, links, width, gap), "",
        _heading("ANNUNCIATORS", width, notice, "warning"), *banks,
    ]
