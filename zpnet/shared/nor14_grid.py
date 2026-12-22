"""Continuous NOR14 surface. Empty cells are virtual, never training samples."""
from bisect import bisect_left
from statistics import median

POLICY = "CONTINUOUS_V1"
# Prior information equivalent to ten seconds at 1 ns edge separation.
PRIOR_NS2 = 10.


def baseline_ns(model):
    """An explicit target is known before the first local reference minute."""
    ref = model.get("reference")
    return ref["lap_ns"] if ref else model.get("target_ns")


def rating(node):
    if "weight" in node:
        return "REPEATED" if node["weight"]["n"] > 1 else "SINGLE"
    if "sum_dd" not in node:
        return "LEGACY"
    # Evidence relative to the prior, not a probability of accuracy.
    return "DIRECT" if node["sum_dd"] >= PRIOR_NS2 else "WEAK"


class Surface:
    """Use the same interpolation in acquisition, the display and replay."""

    def __init__(self, precision, rough, seed):
        self.nodes = {int(k): v for k, v in rough.items()}
        self.nodes.update((int(k), v) for k, v in precision.items())
        self.keys = sorted(self.nodes)
        self.seed = seed

    @classmethod
    def stored(cls, part, seed):
        return cls(part["curves"]["ALL"], part.get("provisional", {}), seed)

    def center(self):
        """One vote per populated level, matching the to_median replay."""
        return median(self._weight(k) for k in self.keys) if self.keys else self.seed

    def _weight(self, k):
        node = self.nodes[k]
        return node["weight"]["mean"] if "weight" in node else node["current_wf"]

    def at(self, x, *, endpoint_median=None):
        """Return wF, archival source and evidence grade in grid units."""
        x = round(x, 10)
        if not self.keys:
            return self.seed, "PROVISIONAL", "PRIOR"
        i = bisect_left(self.keys, x)
        a = self.keys[max(0, i - 1)]
        b = self.keys[min(i, len(self.keys) - 1)]
        if x == b:
            a = b

        if a == b and abs(x - a) <= .5 and "weight" not in self.nodes[a]:
            return self._weight(a), "PROVISIONAL", rating(self.nodes[a])
        if a == b and x != a:
            # Unmodified lookup remains available to learning priors, the
            # historical control and campaigns started before median taper.
            w = self._weight(a)
            if endpoint_median is not None:
                distance = abs(x - a)
                w += distance / (4 + distance) * (endpoint_median - w)
            return w, "CLAMPED", "ENDPOINT"
        w = self._weight(a)
        if a != b:
            w += (x-a)/(b-a) * (self._weight(b)-w)
        if b - a > 1:
            return w, "INTERPOLATED", "BRIDGE"
        grades = [rating(self.nodes[k]) for k in (a, b)]
        for grade in ("WEAK", "LEGACY", "DIRECT", "SINGLE", "REPEATED"):
            if grade in grades:
                source = "APPLIED" if grade in ("SINGLE", "REPEATED") else "PROVISIONAL"
                return w, source, grade


def observe(part, key, seed, target, rise, fall, sequence):
    """Bound the prediction, never the sufficient statistics of the fit."""
    d = fall - rise
    if d == 0 or key in part["curves"]["ALL"]:
        return False
    rough = part.setdefault("provisional", {})
    node = rough.get(key)
    if node is None:
        prior = Surface.stored(part, seed).at(int(key))[0]
        node = rough[key] = dict(current_wf=prior)
    if "sum_dd" not in node:
        # Existing provisional weights become priors exactly once.
        node.update(prior=node["current_wf"], seconds=0, sum_dd=0., sum_dy=0.)
    node["seconds"] += 1
    node["last_sequence"] = sequence
    node["sum_dd"] += d * d
    node["sum_dy"] += d * (target - rise)
    w = (PRIOR_NS2 * node["prior"] + node["sum_dy"]) / (PRIOR_NS2 + node["sum_dd"])
    node["current_wf"] = min(1., max(0., w))
    return True
