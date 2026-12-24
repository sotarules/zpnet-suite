"""Filled crossover residuals. All times in ns, coordinates in grid units."""
from collections import Counter
from copy import deepcopy
from math import floor

from zpnet.shared.nor14_grid import Surface

# HIGH1 uses the same physical boundary as the precision fit. The correction
# has full authority at equal edges and vanishes continuously at either limit.
MIN_SEPARATION_NS = 1.


def edge_factor(delta_ns):
    return max(0., 1. - abs(delta_ns) / MIN_SEPARATION_NS)


# Archived q revisions retain their original coordinate window.
LEFT, RIGHT = 63, 71   # q .315 and .355 on the .005 grid
PRIOR_SECONDS = 10.


def window(x):
    return max(0., min(1., x - LEFT, RIGHT - x))


def lookup(part, x):
    nodes = part["offsets_ns"]
    k = floor(x)
    t = x - k
    return (1-t)*nodes.get(str(k), 0.) + t*nodes.get(str(k+1), 0.)


def empty():
    return dict(seconds=0, q={}, high1={})


def combine(history, live):
    result = deepcopy(history)
    result["seconds"] += live["seconds"]
    for name in ("q", "high1"):
        for key, terms in live[name].items():
            node = result[name].setdefault(key, {})
            for term, value in terms.items():
                node[term] = node.get(term, 0.) + value
    return result


def accumulate(data, model, batch, scale):
    """Keep moments for re-fitting b against any later version of the wF grid.

    Each unit interval is linear inside the observed range. Split evidence
    between its two nodes. D and Dt let us recompute sum(wF * (fall-rise))
    without retaining individual seconds, even after a gap is populated.
    """
    data["seconds"] += len(batch)
    by_edge = model.get("sensor") == "high1"
    axes = (("high1", model["high1"]),) if by_edge else (("q", model), ("high1", model["high1"]))
    for name, part in axes:
        surface = Surface.stored(part, model["seed"])
        for q, rise, fall, _, _, _, mv, _ in batch:
            # Fit residual = g(D) * b(mV). Retain sum(g*y), sum(g*D)
            # and sum(g^2) so refitting wF never needs the original samples.
            g = edge_factor(fall - rise) if by_edge else 1.
            if not g:
                continue
            qx = round(q*scale, 10) if not by_edge and q is not None else None
            x = qx if name == "q" else mv
            if x is None:
                continue
            x = round(x, 10)
            k = floor(x)
            t = x-k
            for i, f in ((k, 1-t), (k+1, t)):
                if not f or (name == "q" and not window(i)):
                    continue
                terms = data[name].setdefault(f"{k}/{i}", {})
                d = f*g*(fall-rise)
                inside = g*g if by_edge else (window(qx) if qx is not None else 0.)
                values = dict(n=f*g*g, inside=f*inside,
                              y=f*g*(model["reference"]["lap_ns"]-rise), D=d, Dt=d*t)
                # Beyond the hull the median taper is nonlinear. The hull can
                # only grow. Cache the taper moment for each possible nearer
                # endpoint, including the rough half-cell hold before promotion.
                if surface.keys and d:
                    for edge in (range(surface.keys[0], k, -1), range(surface.keys[-1], k+1)):
                        for j in edge:
                            distance = abs(x-j)
                            if distance:
                                term = ("near" if distance <= .5 else "far") + str(j)
                                values[term] = d*distance/(4+distance)
                for term, value in values.items():
                    terms[term] = terms.get(term, 0.) + value


def fit(part, seed, intervals, primary, max_missing):
    curve = Surface.stored(part, seed)
    center = curve.center()
    support, inside, residual = Counter(), Counter(), Counter()
    for key, m in intervals.items():
        k, i = map(int, key.split("/"))
        support[i] += m["n"]
        inside[i] += m["inside"]
        if curve.keys and (k < curve.keys[0] or k >= curve.keys[-1]):
            edge = curve.keys[0] if k < curve.keys[0] else curve.keys[-1]
            w = curve.at(edge)[0]
            taper = m.get(f"far{edge}", 0.)
            if "weight" in curve.nodes[edge]:
                taper += m.get(f"near{edge}", 0.)
            weighted = w*m["D"] + (center-w)*taper
        else:
            w = curve.at(k)[0]
            weighted = w*m["D"] + (curve.at(k+1)[0]-w)*m["Dt"]
        residual[i] += m["y"] - weighted

    nodes = {}
    for i, n in support.items():
        factor = window(i) if primary else inside[i]/n
        if factor:
            nodes[str(i)] = factor*residual[i]/(n+PRIOR_SECONDS)
    keys = sorted(support)
    for a, b in zip(keys, keys[1:]):
        if b-a-1 <= max_missing and str(a) in nodes and str(b) in nodes:
            for i in range(a+1, b):
                nodes[str(i)] = nodes[str(a)] + (i-a)/(b-a)*(nodes[str(b)]-nodes[str(a)])
    return nodes


def refresh(model, max_missing):
    data = model["b_evidence"]
    if model.get("sensor") == "high1":
        part = model["high1"]
        part["offsets_ns"] = fit(part, model["seed"], data["high1"], False, max_missing)
        return
    for name, part in (("q", model), ("high1", model["high1"])):
        part["offsets_ns"] = fit(part, model["seed"], data[name], name == "q", max_missing)
