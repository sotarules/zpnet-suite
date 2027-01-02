"""CLOCKS DAC profiles and one-time gain conversion. Only the CLOCKS service writes the DACs.

A durable request contains the original integer codes in 5 V units. Never
derive a new setpoint by doubling a code found after a process restart.
"""
from dataclasses import asdict, dataclass
import json

# Keep the same key. Older software must reject an unknown mode BEFORE
# it could apply 2x gain to an already doubled register.
KEY = "CLOCKS_DAC_GAIN_TEST"
LANES = ("ocxo1", "ocxo2")
MIXED = "DAC1_1X_DAC2_2X"
RETURN = "RETURN_TO_2X"
CONVERT = "COMMISSION_BOTH_1X"
BOTH = "DAC1_1X_DAC2_1X"


@dataclass(frozen=True)
class GainPlan:
    mode: str
    ocxo1: int
    ocxo2: int

    def __post_init__(self):
        if self.mode not in (MIXED, RETURN, CONVERT, BOTH):
            raise ValueError("Unknown CLOCKS gain request")
        # Integer 5 V equivalents for commissioning only. Production setpoints
        # (including half codes and fractional dither) live in CLOCKS_CONTROL_V1.
        dac2_limit = 65535 // 2 if self.mode in (CONVERT, BOTH) else 33 * 65536 // 50
        for name, limit in zip(LANES, (65535 // 2, dac2_limit)):
            code = self.base(name)
            if type(code) is not int or not 0 < code <= limit:
                raise ValueError(f"{name} cannot preserve code {code} at the requested gain")

    def base(self, name):
        return getattr(self, name)

    def gain(self, name):
        if self.mode in (CONVERT, BOTH):
            return 1
        return 1 if self.mode == MIXED and name == "ocxo1" else 2

    def raw(self, name):
        return self.base(name) * (2 // self.gain(name))

    def check_retained(self, codes):
        # Either side of an interrupted transition, or a zero-scale reset.
        for name in LANES:
            allowed = {0, self.base(name)}
            if name == "ocxo1" or self.mode == CONVERT:
                allowed.add(2 * self.base(name))
            if codes[name] not in allowed:
                raise RuntimeError(f"Unexpected {name} input {codes[name]}, expected {sorted(allowed)}")

    def payload(self):
        return json.dumps(asdict(self), allow_nan=False)


def load(db):
    rows = db.execute("SELECT payload FROM config WHERE config_key = %s", (KEY,)).fetchall()
    if len(rows) > 1:
        raise RuntimeError("Duplicate CLOCKS gain requests")
    return GainPlan(**rows[0][0]) if rows else None


def replace(db, previous, new):
    """Compare and replace the durable request during commissioning and recovery."""
    if previous is None:
        cur = db.execute("INSERT INTO config (config_key, payload) VALUES (%s, %s::jsonb)",
                         (KEY, new.payload()))
    elif new is None:
        cur = db.execute("DELETE FROM config WHERE config_key = %s AND payload = %s::jsonb",
                         (KEY, previous.payload()))
    else:
        cur = db.execute("UPDATE config SET payload = %s::jsonb "
                         "WHERE config_key = %s AND payload = %s::jsonb",
                         (new.payload(), KEY, previous.payload()))
    if cur.rowcount != 1:
        raise RuntimeError("CLOCKS gain request changed during commissioning")
