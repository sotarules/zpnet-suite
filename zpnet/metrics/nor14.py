"""Read-only NOR14 training screen. The live PHOTONS second owns every decision."""
import math
import threading
import time
from itertools import zip_longest

from zpnet.shared.display_format import nor14_baseline
from zpnet.shared.nor14_grid import Surface, POLICY
from zpnet.shared.photons_advisory import NOR15_SERVO_Q_REVISION, advisory, nor15_nominal
from zpnet.shared.photons_voltage import HIGH1_MODEL, Q_MODELS


class PanelLine(str):
    """Keep text (including the map key) readable without terminal colors."""

    def __new__(cls, *parts):
        line = super().__new__(cls, "".join(s for _, s in parts))
        line.spans = []
        start = 0
        for role, s in parts:
            if role and s:
                line.spans.append((start, start + len(s), role))
            start += len(s)
        return line


def _key(item):
    return item["profile"], item["session"], item["mode"], item["revision"]


class ReportCache:
    """Fetch in the background on entry, a new revision or a new training minute.

    A command reply may lead or trail the publication. Only matching revisions
    supply grids. A new block can change scores without changing coefficients.
    """

    def __init__(self, read):
        self.read = read
        self.lock = threading.Lock()
        self.report = None
        self.busy = False
        self.retry_at = 0.

    def get(self, live):
        with self.lock:
            info = self.report
            if info and _key(info) != _key(live):
                info = None
            # RISE_ONLY uses only the immutable grid. Its running minute
            # counters come directly from the live background observation.
            if info and (live["mode"] == "RISE_ONLY" or info["blocks"] == live["blocks"]):
                return info, None
            if time.monotonic() < self.retry_at:
                return info, "Training details unavailable. Retrying."
            if not self.busy:
                self.busy = True
                threading.Thread(target=self._load, args=(_key(live),),
                                 name="metrics-nor14", daemon=True).start()
            return info, "Loading training details..."

    def _load(self, requested):
        try:
            info = self.read()
            if _key(info) != requested or info["model"]["revision"] != info["revision"]:
                # A boundary can put the command ahead of the stream.
                with self.lock:
                    self.retry_at = time.monotonic() + 1
                return
        except Exception:
            with self.lock:
                self.retry_at = time.monotonic() + 5
        else:
            with self.lock:
                self.report = info
                self.retry_at = 0.
        finally:
            with self.lock:
                self.busy = False


def _num(value, fmt=".6f"):
    return "-" if value is None else format(value, fmt)


def _title(text):
    return PanelLine(("title", text))


def _columns(left, right, width, gap=5):
    """Stack the two tables on a smaller screen, retaining full precision."""
    size = max(map(len, left)) + gap
    if size + max(map(len, right)) > width:
        return [*left, "", *right]
    rows = []
    for a, b in zip_longest(left, right, fillvalue=""):
        line = PanelLine((None, a.ljust(size) + b))
        line.spans = list(getattr(a, "spans", ()))
        line.spans.extend((i + size, j + size, role) for i, j, role in getattr(b, "spans", ()))
        rows.append(line)
    return rows


_PAUSES = {
    "MOVING": "The instrument is moving.",
    "AWAY": "Outside the selected training area.",
    "NO_SITE": "The selected training location is missing.",
    "NO_FIX": "Waiting for a position fix.",
    "STALE_FIX": "Waiting for a fresh position fix.",
    "NOT_NAV": "The receiver is not navigating.",
    "GNSS_QUALITY": "Waiting for a reliable position and clock.",
    "HEALTH": "Waiting for clean measurements.",
    "PAIRS": "Waiting for complete pulse pairs.",
    "ADC": "Waiting for voltage readings.",
    "STORAGE_ERROR": "Could not save training. Check the NOR14 report.",
}
_REASONS = {
    "WARMUP": "Filling the first minute of readings",
    "NO_DIRECTION": "Waiting for a clear rise or fall",
    "NO_COVERAGE": "Missing nearby weights",
    "ADC": "Missing voltage reading",
    "THRESHOLD": "Threshold outside the pulse",
    "PAIRS": "Too few usable pairs",
    "NO_PAIRS": "No pulse pairs",
    "NO_ACCEPTED_RACES": "No usable timings this second",
    "HEALTH": "Measurement quality",
    "FAULT": "Calibration fault",
}


def _parked(g):
    if g["reason"] in ("DWELL", "HEALTH", "PAIRS", "ADC"):
        return f"   Parked {g['dwell_s']}/{g['required_s']} s"
    return ""


def _background(c, width):
    """Show the live learner separately from the published LAP."""
    auto = c.get("background")
    if c["mode"] not in ("FROZEN", "RISE_ONLY") or not auto:
        return []
    gate = c["gate"]
    reason = gate["reason"]
    label = f"Background AUTO  {auto['profile']}  Rev {_num(auto['revision'], 'd')}   "
    if auto["error"]:
        role = "error"
        status = f"{reason}   {auto['error'].splitlines()[0]}"
    else:
        role = "many" if reason == "LEARNING" else "warning"
        status = reason + _parked(gate) + f"   {gate['site']}"
    if c["mode"] == "RISE_ONLY" and len(label) + len(status) > width:
        return [_title(label.rstrip()), PanelLine((role, status[:width]))]
    return [PanelLine(("title", label), (role, status[:max(0, width - len(label))]))]


def _status(c, campaign):
    g = c["gate"]
    reason = g["reason"]
    if c["status"] == "FAULT":
        return PanelLine(("error", "FAULT    "), (None, c.get("error") or "Calibration unavailable"))
    if c["mode"] == "FROZEN":
        name = campaign.get("campaign") or "Science campaign"
        return PanelLine(("title", "FROZEN     "), (None, f"Weights locked for {name}."))
    if reason == "LEARNING":
        text = "One minute held for quality checks." if g["pending"] else "Collecting a minute of readings."
        return PanelLine(("many", "LEARNING   "), (None, f"Parked at {g['site']}. {text}"))
    if reason == "DWELL":
        return PanelLine(("once", "PARKED     "),
                         (None, f"Checking for movement at {g['site']}   {g['dwell_s']}/{g['required_s']} seconds"))
    role = "error" if reason == "STORAGE_ERROR" else "warning"
    message = _PAUSES.get(reason, reason.replace("_", " ").capitalize())
    return PanelLine((role, "PAUSED     "), (None, message + _parked(g)))


# Evidence describes the origin of the estimate, independently of its spread.
_EVIDENCE_ROLE = {
    "REPEATED": "repeat", "SINGLE": "repeat", "DIRECT": "repeat",
    "WEAK": "warning", "LEGACY": "warning",
    "BRIDGE": "estimate", "ENDPOINT": "estimate", "PRIOR": "dim",
}


def _timing(lap, width):
    if lap.get("model") not in Q_MODELS:
        return [f"Timing model   {lap.get('model') or 'Unavailable'}   /   No paired LAP for this observation."]
    source = lap["source"]
    servo_q = lap["model"] == "NOR15" and lap.get("revision") == NOR15_SERVO_Q_REVISION
    if lap.get("application"):
        role = _EVIDENCE_ROLE[lap["quality"]]
        label = f"APPLIED  Weight {_num(lap['fall_weight'])}   Evidence {lap['quality']}"
    elif servo_q and nor15_nominal(lap["revision"], source):
        role, label = "many", f"NOMINAL  Using fixed weight {_num(lap['fall_weight'])}"
    elif source == "APPLIED":
        kind = "fixed" if lap["model"] == "NOR15" else "learned"
        role, label = "many", f"APPLIED  Using {kind} weight {_num(lap['fall_weight'])}"
    elif source == "PROVISIONAL":
        role, label = "warning", f"PROVISIONAL  Early estimate {_num(lap['fall_weight'])}"
    elif source == "INTERPOLATED":
        role, label = "once", f"INTERPOLATED  Estimated weight {_num(lap['fall_weight'])}"
    elif source == "CLAMPED":
        role, label = "once", f"CLAMPED  Using nearest endpoint weight {_num(lap['fall_weight'])}"
    else:
        role = "warning" if source == "FIXED" else "error"
        reason = _REASONS.get(lap["reason"], lap["reason"].replace("_", " "))
        label = (f"FIXED {lap['fall_weight']:.2f}" if source == "FIXED" else "UNAVAILABLE") + "  " + reason
    value = "-" if lap["lap_ns"] is None else f"{lap['lap_ns']:,.6f} ns"
    lines = [PanelLine(("title", f"LAP NOW  {value}   "), (role, label))]
    hour = lap.get("lap_buckets", {}).get("60_min")
    if hour:
        applied, fixed = hour["applied_seconds"], hour["fixed_seconds"]
        interpolated = hour.get("interpolated_seconds", 0)
        clamped = hour.get("clamped_seconds", 0)
        provisional = hour.get("provisional_seconds", 0)
        timed = applied + interpolated + clamped + provisional + fixed
        if lap.get("application") or servo_q:
            lines.append(f"Last hour (s)  Timed {timed}  Unavailable {hour['unavailable_seconds']}  "
                         f"Missing {hour['missing_seconds']}")
            return lines
        counts = (f"Last hour (s)  APPLIED {applied}  INTERPOLATED {interpolated}"
                  f"  CLAMPED {clamped}  FIXED {fixed}")
        gaps = f"PROVISIONAL {provisional}  Unavailable {hour['unavailable_seconds']}  Missing {hour['missing_seconds']}"
        share = f"   APPLIED {applied / timed:.1%} of timed seconds" if timed else ""
        summary = counts + "  " + gaps
        if len(summary) > width:
            lines.extend([counts, gaps + share if len(gaps + share) <= width else gaps])
        else:
            lines.append(summary + share if len(summary + share) <= width else summary)
    return lines


_LEGS = {"ASC": "Rising", "DESC": "Falling", "ALL": "Levels"}


def _separation(c):
    """Use the producer's crossover decision, including at exact equality."""
    return f"FL-RL {c['delta_ns']:+.3f} ns" + ("  CROSSOVER" if c.get("crossover") else "")


class Grid:
    """Plot exact grid points. Keep evidence separate from the operational curve."""

    def __init__(self, name, observation, model, step):
        self.name = name
        self.is_q = name == "q"
        key = "q" if self.is_q else "high1_mv"
        self.data = observation
        self.value = observation[key]
        self.scale = round(1 / step)
        self.points = {leg: {round(node[key] * self.scale): node for node in nodes}
                       for leg, nodes in model["curves"].items()}
        self.pooled = "ALL" in self.points
        self.provisional = {round(node[key] * self.scale): node["current_wf"]
                            for node in model.get("provisional", ())}
        self.surface = None
        if self.pooled and observation.get("lookup") == POLICY:
            self.surface = Surface(self.points["ALL"],
                {round(n[key] * self.scale): n for n in model.get("provisional", ())}, observation["seed"])
        self.levels = set(self.provisional).union(*(nodes.keys() for nodes in self.points.values()))
        self.bracket = ()
        if self.value is not None:
            pos = round(self.value * self.scale, 10)
            self.bracket = tuple(sorted({math.floor(pos), math.ceil(pos)}))

    def estimate(self, k):
        return self.surface.at(k, endpoint_median=self.data.get("endpoint_median"))

    def level(self, k):
        return format(k / self.scale, ".3f" if self.is_q else ".0f")

    def active(self, leg):
        if self.pooled:
            return True
        mix = self.data.get("asc_fraction")
        return (mix > 0 if leg == "ASC" else mix < 1) if mix is not None else self.data["direction"] == leg

    def caption(self):
        value = _num(self.value, ".6f" if self.is_q else ".3f")
        if not self.is_q:
            value += " mV"
        trend = "" if self.pooled else "  " + _LEGS.get(self.data["direction"], "Steady")
        mix = self.data.get("asc_fraction")
        if mix is not None and 0 < mix < 1:
            trend += f" (blend {mix:.0%} rising)"
        detail = self.data["status"]
        if self.data.get("application"):
            detail = f"APPLIED  Weight {_num(self.data['fall_weight'])}   Evidence {self.data['quality']}"
        elif detail in ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL"):
            detail = f"{detail}  Weight {_num(self.data['fall_weight'])}"
        elif detail == "NO_COVERAGE":
            missing = []
            for leg in self.points:
                title = _LEGS[leg]
                holes = [self.level(k) for k in self.bracket if k not in self.points[leg]]
                if holes and self.active(leg):
                    missing.append((" and ".join(holes) if mix in (0, 1, None)
                                    else title.lower() + " " + ", ".join(holes)))
            if missing:
                detail = "Missing " + " / ".join(missing)
            else:
                detail = _REASONS[detail]
        else:
            detail = _REASONS.get(detail, detail)
        role = "many" if self.data["status"] == "APPLIED" else "once"
        if self.data.get("application"):
            role = _EVIDENCE_ROLE[self.data["quality"]]
        return PanelLine(("title", f"{self.name:<5}  {value}{trend}   "), (role, detail))

    def coverage(self, width):
        if not self.levels:
            return ["No visits yet. A visit near or through a level adds a weight." if self.pooled
                    else "No visits yet. A pass through a new level adds a weight."]
        # Keep the complete domain, including provisional levels outside the measured range.
        lo, hi = min(self.levels), max(self.levels)
        summary = width >= 112
        available = max(1, width - (60 if summary else 26))
        spacing = min(3, max(1, available // (hi - lo + 1)))
        stride = available // spacing
        result = []
        for start in range(lo, hi + 1, stride):
            stop = min(start + stride - 1, hi)
            for leg in self.points:
                title = _LEGS[leg]
                nodes = self.points[leg]
                label = title if self.pooled else ("> " if self.active(leg) else "  ") + title
                parts = [("title" if self.active(leg) else None,
                          f"{label:<10}{self.level(start):>5}  ")]
                for k in range(start, stop + 1):
                    n = nodes[k]["weight"]["n"] if k in nodes else 0
                    role, char = (("many", "#") if n >= 5 else ("repeat", "+") if n >= 2
                                  else ("once", "o") if n else ("warning", "P") if k in self.provisional
                                  else ("dim", "."))
                    parts.append(("active" if k in self.bracket and self.active(leg) else role, char))
                    if spacing > 1:
                        parts.append((None, " " * (spacing - 1)))
                parts.append((None, f"  {self.level(stop):<5}"))
                if summary and start == lo:
                    repeats = sum(p["weight"]["n"] > 1 for p in nodes.values())
                    parts.append((None, f"    {len(nodes):3} learned   {repeats:3} repeated"))
                result.append(PanelLine(*parts))
        return result

    def nearby(self, width, *, include_saved=False):
        if not self.bracket and not (include_saved and self.levels):
            return [_title(self.name), "No current signal level."]
        full = width >= 94
        mean_width, visits, spread = (9, 6, 9) if full else (8, 4, 7)

        def scatter(value):
            text = _num(value)
            return text if full else text.removeprefix("0")

        def group(node=None, heading=None, provisional=None):
            if heading:
                cells = heading, "Visits" if full else "Seen", "SD", "SE"
            elif node:
                s = node["weight"]
                cells = _num(s["mean"]), s["n"], scatter(s["sd"]), scatter(s["se"])
            else:
                cells = _num(provisional), 0, "-", "-"
            return (f"{cells[0]:>{mean_width}} {cells[1]:>{visits}}"
                    f" {cells[2]:>{spread}} {cells[3]:>{spread}}")

        name = "q" if self.is_q else "mV"
        level_width, gap_width = (8, 2) if full else (7, 1)
        space = " " * gap_width
        if self.pooled:
            heading = "Weight" if self.provisional else "Mean wF"
            lines = [_title(f"{name:>{level_width}} {group(heading=heading)}")]
            center = round(self.value * self.scale) if self.bracket else min(self.levels)
            center = min(self.scale - 3, max(3, center)) if self.is_q else max(3, center)
            levels = range(center - 3, center + 4)
            if include_saved:
                levels = sorted(self.levels.union(levels)) if self.bracket else sorted(self.levels)
            for k in levels:
                node = self.points["ALL"].get(k)
                mark = k in self.bracket
                estimate = self.provisional.get(k)
                if self.surface:
                    estimate, _, grade = self.estimate(k)
                role = ("many" if node else "warning") if mark else (None if node else "dim")
                label = "  PROVISIONAL" if estimate is not None else ""
                role = "warning" if label else role
                if self.surface:
                    role, label = _EVIDENCE_ROLE[grade], "  " + grade
                lines.append(PanelLine(("active" if mark else None,
                    f"{'>' if mark else ' '}{self.level(k):>{level_width-1}}"),
                    (role, " " + group(node, provisional=estimate) + label)))
            return lines
        lines = [_title(f"{name:>{level_width}} {group(heading='Rising')}"
                        f"{space}{group(heading='Falling')}{space}{'Up - down':>9}")]
        center = round(self.value * self.scale)
        if self.is_q:
            center = min(self.scale - 3, max(3, center))
        else:
            center = max(3, center)
        for k in range(center - 3, center + 4):
            a, b = (self.points[d].get(k) for d in ("ASC", "DESC"))
            gap = f"{a['weight']['mean'] - b['weight']['mean']:+.6f}" if a and b else "-"
            mark = k in self.bracket
            def role(leg, node):
                if mark and self.active(leg):
                    return "many" if node else "warning"
                return None if node else "dim"
            lines.append(PanelLine(("active" if mark else None, f"{'>' if mark else ' '}{self.level(k):>{level_width-1}}"),
                                   (role("ASC", a), " " + group(a)),
                                   (role("DESC", b), space + group(b)), (None, f"{space}{gap:>9}")))
        return lines


def _rise_learner(c):
    """Use the learner's identity and the live coordinates, even under a pin."""
    bg = c.get("background")
    if not bg or bg.get("error") or not bg.get("session") or c["gate"]["reason"] == "RISE_ONLY":
        return None
    return dict(bg, mode="RISE_ONLY", gate=c["gate"], q=c["q"], high1_mv=c["high1"]["high1_mv"])


def _weight_grid(c, model, high):
    part = model["high1"] if high else model
    step = part["step_mv"] if high else model["q_settings"]["step_q"]
    if c["mode"] == "RISE_ONLY":
        # AUTO uses its own seed and endpoint median. Published wF is zero.
        c = dict(c, seed=model["seed"], lookup=POLICY)
    grid = Grid("HIGH1" if high else "q", c, part, step)
    if c["mode"] == "RISE_ONLY":
        grid.data["endpoint_median"] = grid.surface.center()
    return grid


class WeightPage:
    """Keep levels in fixed screen rows as the pooled curve grows."""

    def __init__(self):
        self.owner = self.model = self.center = None
        self.page = 0

    def _window(self, grid, height):
        # Anchor pages to the initial center. Keep one overlap row, and
        # return to the same page after visiting a partial page at either end.
        low, high = (1, grid.scale - 1) if grid.is_q else (0, 3300 * grid.scale)
        count = min(high - low + 1, max(1, height - 5))
        step = max(1, count - 1)
        last = high - count + 1
        origin = min(last, max(low, self.center - count // 2))
        self.page = max((low - origin) // step, min(self.page, math.ceil((last - origin) / step)))
        first = min(last, max(low, origin + self.page * step))
        return range(first, first + count)

    def render(self, row, stale, cache, height, move=0, width=120):
        title = _title("NORMALIZATION")
        if not row or stale:
            return [title, "Waiting for live PHOTONS data."]
        c = row.get("nor14_calibration")
        rise = c and c.get("mode") == "RISE_ONLY"
        if rise:
            c = _rise_learner(c)
            if not c:
                return _rise_panel(row, width)
            title = _title("RISE ONLY   BACKGROUND WEIGHTS")
        if c and c.get("mode") == "NOR15":
            return _nor15_panel(row, width)
        if not c or c.get("sensor") not in ("q", "high1") or not c.get("gate"):
            return [title, "No automatic calibration on this feed."]
        if c.get("status") == "FAULT" or c["revision"] is None:
            return [title, PanelLine(("error", c.get("error") or c["status"]))]

        frozen = c["mode"] == "FROZEN"
        owner = c["profile"], c["sensor"], c["session"], c["mode"], c["revision"] if frozen else None
        if owner != self.owner:
            self.owner, self.model, self.center = owner, None, None
            self.page = 0
        if move is None:  # Home
            self.center, self.page = None, 0
        else:
            self.page += move

        # Keep the previous table labelled with its own revision during refresh.
        info, notice = cache.get(c)
        if info:
            self.model = info["model"]
        model = self.model
        background = _background(c, width)
        if model is None:
            return [title, *background, notice]
        high = c["sensor"] == "high1"
        part = model["high1"] if high else model
        unit = "mV" if high else "q"
        grid = _weight_grid(c, model, high)
        if not grid.pooled:
            return [title, *background, "Directional calibration. Press N for training details."]

        nodes = grid.points["ALL"]
        live = None if grid.value is None else round(grid.value * grid.scale)
        if grid.is_q and live is not None:
            live = min(grid.scale - 1, max(1, live))
        coverage = "No visits yet."
        if nodes:
            lo, hi = min(nodes), max(nodes)
            span = hi - lo + 1
            coverage = (f"Learned {len(nodes)}/{span} levels   {unit} {grid.level(lo)} - {grid.level(hi)}"
                        f"   Gaps {span - len(nodes)}")
        if grid.provisional:
            coverage += f"   PROVISIONAL {len(grid.provisional)}"
        if self.center is None:
            self.center = (min(grid.levels) + max(grid.levels)) // 2 if grid.levels else live
            if self.center is None and grid.surface and grid.is_q:
                self.center = grid.scale // 2

        state = "FROZEN" if frozen else c["gate"]["reason"] + _parked(c["gate"])
        heading = ("RISE ONLY   TRAINING " + ("HIGH1" if high else "QFI")) if rise else "NORMALIZATION"
        banner = f"{heading}  {c['profile']}  Rev {model['revision']}   {state}"
        baseline = nor14_baseline(model)
        if len(banner) + 2 + len(baseline) <= width:
            lines = [_title(f"{banner}  {baseline}")]
        else:
            lines = [_title(banner), baseline]
            height -= 1
        window = self._window(grid, height - len(background)) if self.center is not None else ()
        if model["revision"] != c["revision"]:
            now = PanelLine(("once", f"Live rev {c['revision']}   {notice}"))
            live = None
        else:
            lap = row["nor12r"]
            now = f"HIGH1 {_num(grid.value, '.3f')} mV" if high else f"q now {_num(grid.value)}"
            if rise:
                now += ("   Published LAP unavailable" if lap["lap_ns"] is None
                        else f"   Published wF {_num(lap['fall_weight'])}")
            elif lap.get("model") in Q_MODELS:
                state = lap.get("application", lap["source"])
                now += f"   {state}   wF {_num(lap['fall_weight'])}"
                if "b_ns" in lap:
                    now += f"   b {1000*lap['b_ns']:+.2f} ps"
            if high and c.get("delta_ns") is not None:
                now += "   " + _separation(c)
            if live is not None and live not in window:
                move = "PgUp" if live < window.start else "PgDn"
                if high:
                    coverage += f"   ({move})"
                else:
                    now += f"   ({move} to q)"
            if high and len(now) > width:
                now = " ".join(now.split())
            if high and c.get("crossover"):
                now = PanelLine((None, now.removesuffix("CROSSOVER")), ("warning", "CROSSOVER"))
        lines.extend([now, coverage, *background])
        if not window:
            return lines

        heading = _title(f"{unit:>7}  {'Coefficient':>11}  {'Visits':>9}  {'SD':>10}")
        if grid.surface:
            offsets = "offsets_ns" in part
            residuals = model.get("high1_residual_ps" if high else "q_residual_ps", {})

            compact = width < (109 if offsets else 99)

            def columns(w, visits, spread, evidence, seconds, b, count, bias, residual):
                if compact:
                    return (f" {w:>8} {visits:>4} {spread:>8} {evidence:<8} {seconds:>5}"
                            + (f" {b:>8}" if offsets else "")
                            + f" {count:>6} {bias:>8} {residual:>8}")
                return (f" {w:>11} {visits:>6} {spread:>9} {evidence:<8} {seconds:>6}"
                        + (f" {b:>9}" if offsets else "")
                        + f" {count:>10} {bias:>18} {residual:>16}")

            b_label = "b0 ps" if high else "b ps"
            headers = (("wF", "V", "wF SD", "Evidence", "Fast", b_label, "Res N", "Mean ps", "SD ps")
                       if compact else ("Coefficient", "Visits", "wF SD", "Evidence", "Fast s", b_label,
                                        "Residual N", "Residual Mean (ps)", "Residual SD (ps)"))
            heading = _title(f"{unit:>7}" + columns(*headers))
        lines.append(heading)
        for k in window:
            weight = nodes[k]["weight"] if k in nodes else None
            n = weight["n"] if weight else 0
            mean = _num(weight["mean"] if weight else grid.provisional.get(k))
            sd = _num(weight["sd"]) if weight else "-"
            label = "  PROVISIONAL" if k in grid.provisional else ""
            role = "warning" if label else "dim" if not n else "once" if n == 1 else "repeat"
            if grid.surface:
                value, _, grade = grid.estimate(k)
                mean = _num(value)
                seconds = grid.surface.nodes.get(k, {}).get("seconds", 0)
                role = _EVIDENCE_ROLE[grade]
                b = f"{1000*part['offsets_ns'].get(str(k), 0.):+.2f}" if offsets else ""
                cell = residuals.get(str(k), {})
                count = cell.get("n", 0)
                bias = _num(cell.get("mean"), "+.2f")
                residual = _num(cell.get("sd"), ".2f")
                body = columns(mean, n, sd, grade, seconds, b, count, bias, residual)
            else:
                body = f"  {mean:>11}  {n:>9,}  {sd:>10}{label}"
            mark = k == live
            lines.append(PanelLine(("active" if mark else role, f"{'>' if mark else ' '}{grid.level(k):>6}"),
                                   (role, body)))
        if grid.surface:
            hint = "b0 at FL=RL   b applied above" if high else "wF SD 2+ visits  Residual SD 2+ AUTO s"
            lines.append(_title("PgUp/PgDn  Home center  N details  " + hint))
            return lines
        lines.append(_title(f"PgUp/PgDn   Home center   N details   > nearest {unit}   SD = spread (2+ visits)"))
        return lines


def _scores(title, scores, model):
    n = scores["n"]
    span = scores.get("span_h")
    duration = f" over {span * 60:.1f} min" if span is not None else ""
    lines = [_title(f"{title}   {n:,} matches{duration}")]
    columns = ("Bias", "Spread", "RMS error", "Drift / h")
    lines.append(f"{'Method':<12}" + "".join(f"{s:>12}" for s in columns))
    methods = ((model, "high1_ps"), ("q", "q_ps")) if model == HIGH1_MODEL else (
        (model, "q_ps"), ("HIGH1", "high1_ps"))
    for label, key in (*methods, ("Fixed 0.33", "fixed_ps"), ("RAW", "raw_ps")):
        d = scores[key]
        mean, sd = d["mean"], d["sd"]
        rms = math.sqrt(mean**2 + (n-1)/n * (sd or 0.)**2)
        values = (mean, sd, rms, d.get("slope_ps_hr"))
        lines.append(f"{label:<12}" + "".join(f"{_num(v, '.2f'):>12}" for v in values))
    return lines


def _comparison(c, info, width, model):
    lines = [_title("TIMING STABILITY (ps)  Matches   APPLIED, INTERPOLATED, CLAMPED, PROVISIONAL")]
    if c["mode"] == "FROZEN":
        return lines + ["Scores for the pinned revision stay fixed during the campaign."]
    minutes = c["comparison"]
    seconds = info["comparison_seconds"] if info and info["blocks"] == c["blocks"] else None
    tables = []
    if minutes["n"]:
        tables.append(_scores("Full minutes", minutes, model))
    if seconds and seconds["n"]:
        tables.append(_scores("Single seconds", seconds, model))
    if not tables and c.get("matched_seconds"):
        lines.append(f"{c['matched_seconds']} matched seconds. Loading the scores.")
    elif not tables:
        lines.append("Waiting for saved readings where both methods supplied a weight.")
    else:
        lines.extend(_columns(*tables, width) if len(tables) == 2 else tables[0])
        lines.append("Bias is the average offset. Drift near zero means less change over time.")
    return lines


def _visits(grids):
    """One latest visit per node, sorted by saved sequence, not wall time."""
    records = [(node["last_sequence"], grid.name, leg, grid.level(k), node)
               for grid in grids for leg, curve in grid.points.items()
               for k, node in curve.items() if node.get("last_wf") is not None and node.get("last_sequence") is not None]
    if not records:
        return ["No saved sequence details for individual visits yet."]
    pooled = all(g.pooled for g in grids)
    rows = [_title("LAST VISIT PER LEVEL    Highest saved sequences first"),
            "Sequence  Signal   Level     Old mean      Visit   New mean    Count" if pooled else
            "Sequence  Signal   Level     Trend      Old mean      Visit   New mean    Count"]
    for seq, name, leg, level, node in sorted(records, key=lambda r: r[0], reverse=True)[:4]:
        n, mean = node["weight"]["n"], node["weight"]["mean"]
        visit = node["last_wf"]
        previous = (mean * n - visit) / (n - 1) if n > 1 else None
        trend = "" if pooled else f"{_LEGS[leg]:<7}  "
        rows.append(f"{seq:>8}  {name:<6} {level:>7}     {trend}"
                    f"{_num(previous):>10} {visit:10.6f} {mean:10.6f} {n:8}")
    return rows


def _rise_panel(row, width):
    c = row["nor14_calibration"]
    auto = c.get("background")
    gate = c.get("gate") or {}
    reason = gate.get("reason", "RISE_ONLY")
    lines = [_title("NOR14   RISE ONLY")]
    if auto and reason != "RISE_ONLY":
        lines.extend(_background(c, width))
        if not auto["error"]:
            lines.append(f"Session minutes {_num(auto.get('blocks'), 'd')}    q {_num(c['q'])}    "
                         f"HIGH1 {_num(c['high1']['high1_mv'], '.3f')} mV")
            lines.append(f"Nodes (precision + provisional)    "
                         f"QFI {auto['q_nodes']}+{auto['q_provisional']}    "
                         f"HIGH1 {auto['high1_nodes']}+{auto['high1_provisional']}")
            if reason == "LEARNING":
                q = auto.get("q_prediction", auto)
                lines.append(f"Training only   QFI {q['status']}    HIGH1 {auto['high1']['status']}")
                if gate["pending"]:
                    lines.append("One minute held for quality checks.")
    else:
        lines.append("Temporary paired rise. Learning paused." +
                     (f"   {reason}" if reason != "RISE_ONLY" else ""))
    return [*lines, "", *_timing(row["nor12r"], width)]


def _rise_training(row, cache, width):
    lines = _rise_panel(row, width)
    learner = _rise_learner(row["nor14_calibration"])
    if not learner:
        return lines
    lines.insert(0, "\0" + learner["session"])
    info, notice = cache.get(learner)
    if notice:
        lines.append(PanelLine(("once", notice)))
    if not info:
        return lines

    model = info["model"]
    grids = [_weight_grid(learner, model, high) for high in (False, True)]
    lines.extend(["", nor14_baseline(model),
                  _title("SIGNAL COVERAGE    Background training only"),
                  ". unseen   P provisional   o once   + 2-4 visits   # 5+ visits"])
    tables = []
    for label, grid in zip(("QFI", "HIGH1"), grids):
        caption = label
        if grid.value is not None and grid.levels:
            weight, _, grade = grid.estimate(grid.value * grid.scale)
            caption += f"   Training wF {weight:.6f}   {grade}"
        lines.extend([_title(label), *grid.coverage(width)])
        tables.append([_title(caption), *grid.nearby(width, include_saved=True)])
    lines.extend(["", _title("NEARBY WEIGHTS    All saved levels and current neighbors"),
                  "> current bracket   SD and SE use full visits only",
                  *_columns(*tables, width), "", *_visits(grids),
                  "", _title("PgUp/PgDn   W primary weights")])
    return lines


def _nor15_panel(row, width):
    c = row["nor14_calibration"]
    dac = row.get("laser_dac") or {}
    drive = {"SERVO": "SERVO", "SERVO_Q": "SERVO-Q"}.get(dac.get("mode"), "FIXED DRIVE")
    code = dac.get("commanded_code", c["dac_code"])
    return [_title(f"NOR15   {drive}   {advisory(row)[1]}"), "",
            f"Revision {c['revision']}   DAC code {code}   wF {c['fall_weight']:.9f}   b {c['b_ns']:+.6f} ns",
            f"Assumed threshold {c['threshold_mv']} mV   HIGH1 {_num(c['high1_mv'])}   LOW1 {_num(c['low1_mv'])}",
            f"PD {_num(c['pd_c'])} C   RTD {_num(c['rtd_c'])} C   FL-RL {_num(c['delta_ns'])} ns",
            "Fixed weight. See PHOTONS for science readiness.", "", *_timing(row["nor12r"], width)]


def render(row, stale, cache, width=120):
    if not row or stale:
        return [_title("NOR14   TRAINING"), "",
                PanelLine(("warning", "Waiting for live PHOTONS data." if not row
                           else "PHOTONS feed paused. Waiting for fresh readings."))]
    c = row.get("nor14_calibration")
    if c and c.get("mode") == "RISE_ONLY":
        return _rise_training(row, cache, width)
    if c and c.get("mode") == "NOR15":
        return _nor15_panel(row, width)
    if not c or c.get("sensor") not in ("q", "high1") or not c.get("gate"):
        return [_title("NOR14   TRAINING"), "", "No automatic calibration report on this feed."]

    high = c["sensor"] == "high1"
    gate, h = c["gate"], c["high1"]
    frozen = c["mode"] == "FROZEN"
    lap_model = row["nor12r"].get("model")
    predictor = lap_model if lap_model in Q_MODELS else HIGH1_MODEL if high else "q"
    banner = (f"NOR14   TRAINING    {predictor}   {c['profile']}   "
              f"{'Pinned rev' if frozen else 'Rev'} {_num(c['revision'], 'd')}   Seq {row['sequence']}")
    if c.get("threshold_mv") is not None:
        setting = f"   THRESHOLD {c['threshold_mv']:g} mV"
        if len(banner) + len(setting) <= width:
            banner += setting
    if len(banner) + 17 <= width:
        banner += "    PgUp / PgDn"
    if len(banner) + 13 <= width:
        banner += "    W weights"
    lines = ["\0" + str(c["session"]), _title(banner),
             "Training goal   Keep measured travel time (LAP) steady as the pulse changes.",
             _status(c, row.get("campaign") or {})]
    if c["revision"] is None or c["status"] == "FAULT":
        return lines + ["", *_timing(row["nor12r"], width)]
    q = c["q_prediction"] if high else c
    lines.extend(_background(c, width))
    info, notice = cache.get(c)
    if not frozen:
        distance, speed = _num(gate.get("distance_m"), ".1f"), _num(gate.get("speed_mph"), ".2f")
        current = info if info and info["blocks"] == c["blocks"] else None
        rejected = current["rejected"] if current else None
        lines.append(f"Distance   {distance} m   {speed} mph    "
                     f"Session minutes {c['blocks']}    Rejected fits {_num(rejected, 'd')}")
    lines.extend(["", *_timing(row["nor12r"], width), ""])
    if high and c.get("delta_ns") is not None:
        lines[-1] = PanelLine(("warning" if c.get("crossover") else "title", _separation(c)))
    if notice:
        lines.append(PanelLine(("once", notice)))
    if info:
        model = info["model"]
        lines.append(nor14_baseline(model))
        grids = [Grid("q", q, model, model["q_settings"]["step_q"]),
                 Grid("HIGH1", h, model["high1"], model["high1"]["step_mv"])]
        pooled = all(g.pooled for g in grids)
        lines.extend([_title("SIGNAL COVERAGE    All visits combined, regardless of trend." if pooled else
                            "SIGNAL COVERAGE    A visit is one pass through a level during training."),
                      PanelLine(("dim", ". unseen   "), ("warning", "P PROVISIONAL   " if pooled else ""),
                                ("once", "o once   "), ("repeat", "+ 2-4   "), ("many", "# 5+ visits   "),
                                ("title", "> current level" if pooled else "> active direction")), ""])
        position = ("Threshold position within the pulse" if c["q"] is None
                    else f"Trigger at {c['q']:.1%} of the pulse height")
        if high:
            grids.reverse()
            descriptions = ("Top of the pulse (active)", position + " (comparison only)")
        else:
            descriptions = (position, "Top of the pulse (comparison only)")
        for grid, description in zip(grids, descriptions):
            d = grid.data
            counts = f"{d['nodes']} learned  {d['visits']} visits"
            if grid.provisional:
                counts += f"  {len(grid.provisional)} provisional"
            summary = description + "  " + counts
            details = [summary] if len(summary) <= width else [description, counts]
            lines.extend([grid.caption(), *details, *grid.coverage(width), ""])

    else:
        q_line = f"q   {_num(c['q'])}  {q.get('application', q['status'])}"
        h_line = f"HIGH1   {_num(h['high1_mv'], '.3f')} mV  {h.get('application', h['status'])}"
        lines.extend([h_line + "    " + q_line if high else q_line + "    " + h_line, ""])

    lines.extend(_comparison(c, info, width, predictor))
    if not info:
        return lines

    lines.extend(["", _title("NEARBY WEIGHTS    > marks the levels around the current reading"),
                  "Each weight is the share given to the falling edge. SD shows visit spread."])
    lines.append("SE estimates uncertainty in the mean if visits are independent.")
    if any(g.provisional for g in grids):
        lines.append("PROVISIONAL is an early estimate. Only full visits count toward SD.")
    lines.extend(_columns(*(g.nearby(width) for g in grids), width))
    lines.extend(["", *_visits(grids)])
    return lines
