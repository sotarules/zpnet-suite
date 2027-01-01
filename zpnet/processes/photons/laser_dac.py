"""DRV200 amplitude via the Pi-owned AD5693R.

Construction performs no I/O. SERVO adopts retained inputs and commissions
a cold zero only when automatic control is allowed.
The input register describes a digital setting, independent of analog VOUT.
"""

import copy
import logging
import math
import threading
from datetime import datetime, timezone

from zpnet.shared.ad5693r import read_input, write_register
from zpnet.shared.i2c_identity import I2C_BUS_EXPANDED
from zpnet.shared.photons_voltage import SERVO_THRESHOLD_MV

DAC_BUS = I2C_BUS_EXPANDED
DAC_ADDRESS = 0x4C
REFERENCE_V = 2.5
CODE_SCALE = 65536
STARTUP_DAC_V = 1.75
# Bench ceiling: 1.85 V before the 47 ohm resistor is about 0.954 V
# into 50 ohms. This is a nominal circuit estimate, not an overshoot limit.
MAX_OUTPUT_V = 1.85
MAX_CODE = int(MAX_OUTPUT_V / REFERENCE_V * CODE_SCALE)
WRITE_DAC_AND_INPUT = 0x30
WRITE_CONTROL = 0x40
INTERNAL_REFERENCE_GAIN_ONE = 0x0000


class LaserDac:
    def __init__(self):
        self._lock = threading.RLock()
        self._io_lock = threading.RLock()
        self._state = {
            "schema": "PI_PHOTONS_LASER_DAC_V1",
            "owner": "PI.PHOTONS",
            "device": "AD5693R",
            "bus": DAC_BUS,
            "address": "0x4C",
            "mode": "MANUAL",
            "threshold_mv": SERVO_THRESHOLD_MV,
            "reference_v": REFERENCE_V,
            "gain": 1,
            "max_output_v": MAX_OUTPUT_V,
            "max_code": MAX_CODE,
            "startup_policy": "CONFIGURED_STARTUP_VOLTAGE",
            "state": "UNCONFIGURED",
            "commanded_code": None,
            "commanded_dac_v": None,
            "estimated_mod_v_into_50_ohm": None,
            "readback_input_code": None,
            "last_write_at_utc": None,
            "write_count": 0,
            "last_error": None,
        }

    def snapshot(self):
        """Memory only: safe for fragment ingress; never accesses I2C."""
        with self._lock:
            return copy.deepcopy(self._state)

    def set_automatic(self, enabled, target_mv=None, *, target_q=None):
        """Ownership at ingress. This changes no register."""
        mode = ("SERVO" if target_mv is not None else "NOR12") if enabled else "MANUAL"
        self._update(mode="SERVO_Q" if enabled and target_q is not None else mode,
                     servo_target_mv=target_mv if enabled else None,
                     servo_target_q=target_q if enabled else None)

    def set_threshold(self, mv):
        """Capture the declared PD200T setting alongside the drive at ingress."""
        self._update(threshold_mv=mv)

    def _update(self, **changes):
        with self._lock:
            self._state.update(changes)

    @staticmethod
    def _write(command, value):
        write_register(DAC_BUS, DAC_ADDRESS, command, value)

    @staticmethod
    def _read():
        return read_input(DAC_BUS, DAC_ADDRESS)

    def startup(self, *, commission=True, retain=False, minimum=0):
        """Serialize adoption and commissioning against an early SET_DAC."""
        with self._io_lock:
            if self._state["state"] != "UNCONFIGURED":
                return self.snapshot()
            try:
                state = self.adopt_live_input()
                if not commission or (retain and state is not None):
                    return self.snapshot()
                target = max(minimum, requested_code({"volts": STARTUP_DAC_V}))
                if state is None or state["commanded_code"] != target:
                    state = self.set_code(target)
            except Exception as exc:
                self._update(state="FAULT", last_error=str(exc))
                logging.exception("[photons/dac] startup failed, explicit SET_DAC required")
                return self.snapshot()
            logging.info("[photons/dac] startup DAC=%.6f source=%s",
                         state["commanded_dac_v"], state["startup_policy"])
            return state

    def adopt_live_input(self):
        """Keep the actual input code on a Pi-only restart without a DAC write.

        The AD5693R resets its input/DAC registers to zero on a physical reset.
        Nonzero code is retained configuration from this instrument's sole
        previous Pi owner, not proof of analog VOUT or the reference setting.
        """
        with self._io_lock:
            if self._state["state"] != "UNCONFIGURED":
                raise RuntimeError("laser DAC adoption requires an unconfigured process")
            try:
                code = self._read()
                if type(code) is not int or not 0 <= code <= MAX_CODE:
                    raise RuntimeError(f"retained laser DAC code {code} exceeds safe range 0..{MAX_CODE}")
                if code == 0:
                    self._update(readback_input_code=0)
                    return None
                volts = code * REFERENCE_V / CODE_SCALE
                self._update(
                    state="CONFIGURED", startup_policy="RETAINED_LIVE_DAC_INPUT",
                    commanded_code=code, commanded_dac_v=volts,
                    estimated_mod_v_into_50_ohm=volts * 50 / 97,
                    readback_input_code=code, last_error=None,
                )
                # No write occurred: last_write_at_utc and write_count stay empty.
                return self.snapshot()
            except Exception as exc:
                self._update(state="FAULT", last_error=str(exc))
                raise

    def readback(self):
        """Read input register only; cannot prove reference/gain or analog VOUT."""
        with self._io_lock:
            try:
                code = self._read()
                self._update(readback_input_code=code)
                if (self._state["state"] == "CONFIGURED"
                        and code != self._state["commanded_code"]):
                    raise RuntimeError("laser DAC input register differs from commanded code")
                return self.snapshot()
            except Exception as exc:
                self._update(state="FAULT", last_error=str(exc))
                raise

    def set_code(self, code):
        if type(code) is not int or not 0 <= code <= MAX_CODE:
            raise ValueError(f"code must be an integer in 0..{MAX_CODE}")
        with self._io_lock:
            initialize = self._state["state"] != "CONFIGURED"
            if initialize and self._state["mode"] != "MANUAL":
                raise RuntimeError("Automatic DAC control cannot commission hardware")
            self._update(state="APPLYING")
            try:
                if initialize:
                    self._write(WRITE_DAC_AND_INPUT, 0)
                    self._write(WRITE_CONTROL, INTERNAL_REFERENCE_GAIN_ONE)
                self._write(WRITE_DAC_AND_INPUT, code)
                # Retry this read alone; never replay initialization/zero just
                # because the verification transfer encountered a transient NACK.
                observed = self._read()
                if observed != code:
                    raise RuntimeError(
                        f"laser DAC readback {observed} != requested {code}")
                volts = code * REFERENCE_V / CODE_SCALE
                self._update(
                    state="CONFIGURED", commanded_code=code,
                    commanded_dac_v=volts,
                    estimated_mod_v_into_50_ohm=volts * 50 / 97,
                    readback_input_code=observed,
                    last_write_at_utc=datetime.now(timezone.utc).isoformat(),
                    write_count=self._state["write_count"] + 1,
                    last_error=None,
                )
                return self.snapshot()
            except Exception as exc:
                # Never report the requested code as successfully applied after
                # a partial transaction. Recovery requires another explicit set.
                self._update(state="FAULT", last_error=str(exc))
                raise


def requested_code(args):
    """Validate operator input before any hardware transaction; never clamp."""
    if not isinstance(args, dict) or set(args) not in ({"code"}, {"volts"}):
        raise ValueError("SET_DAC requires exactly code=<integer> or volts=<DAC volts>")
    if "code" in args:
        value = args["code"]
        if isinstance(value, bool) or not str(value).isascii() or not str(value).isdigit():
            raise ValueError("code must be a nonnegative decimal integer")
        code = int(value)
    else:
        if isinstance(args["volts"], bool):
            raise ValueError("volts must be numeric")
        volts = float(args["volts"])
        if not math.isfinite(volts) or not 0 <= volts <= MAX_OUTPUT_V:
            raise ValueError(f"volts must be finite in 0..{MAX_OUTPUT_V}")
        code = min(MAX_CODE, int(volts / REFERENCE_V * CODE_SCALE + 0.5))
    if not 0 <= code <= MAX_CODE:
        raise ValueError(f"code must be in 0..{MAX_CODE}")
    return code
