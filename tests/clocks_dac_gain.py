"""Commission both CLOCKS DACs at 1x. Preview by default. All measurements go to stdout.

zt clocks_dac_gain
sudo -v
zt clocks_dac_gain --apply
zt clocks_dac_gain --verify
zt clocks_dac_gain --restart-check

Only --apply and --restart-check stop and start zpnet-clocks.service. Keep
other operators off campaign controls during the change. CLOCKS alone
writes the converters. Changing gain and code is not atomic, so exclude
the transition and the next ten minutes from rate comparisons.
"""
import argparse
from contextlib import ExitStack
import fcntl
from pathlib import Path
import subprocess
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.processes import send_command
from zpnet.shared import clocks_gain as cg
from zpnet.shared.ad5693r import read_input
from zpnet.shared.db import open_db
from zpnet.shared.i2c_identity import I2C_BUS_LEGACY

SERVICE = "zpnet-clocks.service"
ADDRESSES = {"ocxo1": 0x4E, "ocxo2": 0x4C}


def emit(*items):
    print(*items, flush=True)


def rpc(command, args=None):
    result = send_command(machine="PI", subsystem="CLOCKS", command=command,
                          args=args, retries=1, timeout_s=6)
    if not result.get("success"):
        raise RuntimeError(f"CLOCKS.{command} failed: {result.get('message')}")
    return result["payload"]


def running(idle):
    report = rpc("REPORT")
    startup = report["startup"]
    if (not startup["startup_control_ready"] or startup.get("waiting_for_first_fragment")
            or startup.get("flash_cut_waiting") or (report.get("repair") or {}).get("active")
            or report["operational_state"]["state"] != "RUNNING"):
        raise RuntimeError("Wait for CLOCKS recovery to finish")
    if idle and (report["campaign_state"] != "IDLE" or report.get("campaign")):
        raise RuntimeError(f"Leave TEMPEST idle first ({report.get('campaign')})")


def inputs(info):
    if info["i2c_bus"] != I2C_BUS_LEGACY or info["owner"] != "PI.CLOCKS":
        raise RuntimeError("Unexpected DAC ownership")
    codes = {}
    for name, address in ADDRESSES.items():
        lane = info[name]
        if (int(lane["address"], 16) != address or not lane["readback_valid"]
                or lane["readback_code"] != lane["hw_code"]
                or lane["input_code_now"] != lane["hw_code"]):
            raise RuntimeError(f"Check {name} address, write state and readback")
        codes[name] = lane["hw_code"]
    return codes


def static(info):
    if (info["servo_mode"] != "OFF" or info["dither_operator_enabled"] is not False
            or info["realization_mode"] != "STATIC_ROUNDED"
            or any(info[name]["request_pending"] for name in cg.LANES)):
        raise RuntimeError("Need static CLOCKS with servo and dither already OFF")
    return inputs(info)


def no_campaign(db):
    active = db.execute("SELECT campaign FROM campaign_master "
                        "WHERE campaign_type='TEMPEST' AND active").fetchall()
    if active:
        raise RuntimeError(f"Active TEMPEST campaign: {active[0][0]}")


def show(plan):
    emit("CLOCKS static   Servo OFF   Dither OFF   nominal voltage only")
    for name in cg.LANES:
        emit(f"{name.upper()}   5 V equivalent {plan.base(name):5d}   "
             f"{plan.gain(name)}x register {plan.raw(name):5d}   "
             f"{5 * plan.base(name) / 65536:.9f} V")


def verify(profile, *, expected=None, restart=False):
    with open_db() as db:
        if not profile or profile.mode != cg.BOTH or cg.load(db) != profile:
            raise RuntimeError("Both DACs must be commissioned at 1x first. Use --apply.")
    info = rpc("DAC_INFO", {"read_inputs": True})
    if info.get("gain_profile") != cg.BOTH or info["gain_test"] is not None:
        raise RuntimeError("CLOCKS has not released the gain lock at 1x")
    # Once commissioned the operator owns the targets. Never compare a live
    # servo to the initial conversion codes or replay them on --restart-check.
    codes = static(info) if expected is not None else inputs(info)
    if expected is not None and codes != expected:
        raise RuntimeError(f"DAC inputs {codes} differ from expected {expected}")
    emit(f"CLOCKS 1x/1x   Servo {info['servo_mode']}   {info['realization_mode']}")
    for name in cg.LANES:
        lane = info[name]
        if (lane["output_gain"] != 1 or lane["output_full_scale_voltage"] != 2.5
                or (expected is not None and int(2 * lane["desired"] + 0.5) != codes[name])
                or lane["safe_max_hw_code"] != 65535 or lane["max_target_code"] != 32767.5
                or not 0 <= lane["desired"] <= 32767.5 or lane["write_failures"]
                or lane["nominal_v"] != 2.5 * codes[name] / 65536):
            raise RuntimeError(f"{name} verification failed: {lane}")
        emit(f"{name.upper()}   input register {codes[name]}   nominal {lane['nominal_v']:.9f} V   "
             f"successful code writes since launch {lane['write_successes']}")
        if restart and lane["write_attempts"]:
            raise RuntimeError(f"{name} needed a code write on the powered restart")
    emit("Verified stored profile and live input registers. Gain is commanded, VOUT is calculated.")
    return info


def system(action):
    subprocess.run(["sudo", "-n", "systemctl", action, SERVICE], check=True)


def service_state():
    return subprocess.check_output(
        ["systemctl", "show", SERVICE, "-p", "ActiveState", "--value"], text=True).strip()


def wait_ready():
    end = time.monotonic() + 180
    while True:
        try:
            running(True)
            return
        except (OSError, RuntimeError) as exc:
            if time.monotonic() >= end:
                raise RuntimeError(f"CLOCKS did not become ready. Check journalctl -u {SERVICE}") from exc
            time.sleep(2)


def execute(action):
    with open_db() as db:
        old = cg.load(db)
    installed = old is not None and old.mode == cg.BOTH
    if action == "verify" or (installed and action == "preview"):
        running(False)
        return verify(old)

    stopped = service_state() in ("failed", "inactive")
    if installed and action == "apply" and not stopped:
        running(False)
        return verify(old)
    if action == "restart_check" and (not installed or stopped):
        raise RuntimeError("Need running CLOCKS with both DACs commissioned at 1x")
    if old and old.mode == cg.RETURN:
        raise RuntimeError("Finish the pending legacy return by starting CLOCKS first")
    with open_db() as db:
        no_campaign(db)

    if stopped:
        if not old or old.mode not in (cg.MIXED, cg.CONVERT) or action != "apply":
            raise RuntimeError("Start CLOCKS to establish the current settings first")
        # An interrupted conversion can be retried from its durable absolute codes.
        codes = None
    else:
        running(True)
        if installed:
            codes = static(verify(old))
        else:
            info = rpc("DAC_INFO", {"read_inputs": True})
            codes = static(info)
            if info.get("gain_profile") or info.get("gain_test") != (old.mode if old else None):
                raise RuntimeError("Stored and running gain modes disagree")
            for name in cg.LANES:
                if (info[name]["output_gain"] != (old.gain(name) if old else 2)
                        or (old and codes[name] != old.raw(name))):
                    raise RuntimeError(f"Unexpected gain or code on {name}")

    if installed:
        plan = profile = old
        expected = codes
    else:
        bases = {name: old.base(name) for name in cg.LANES} if old else codes
        plan = cg.GainPlan(cg.CONVERT, **bases)
        profile = cg.GainPlan(cg.BOTH, **bases)
        expected = {name: plan.raw(name) for name in cg.LANES}
        show(plan)
        emit("Gain changes before the code write. Expect a temporary voltage dip.")
    if action == "preview":
        emit("Preview only. Use --apply to commission.")
        return

    emit("Checking stopped hardware and durable state.")
    try:
        if not stopped:
            system("stop")
        if service_state() not in ("inactive", "failed"):
            raise RuntimeError("CLOCKS service is not stopped")
        observed = {name: read_input(I2C_BUS_LEGACY, addr) for name, addr in ADDRESSES.items()}
        if codes is not None and observed != codes:
            raise RuntimeError(f"Physical inputs {observed} differ from CLOCKS {codes}. No request saved.")
        if not installed:
            plan.check_retained(observed)
        with open_db() as db:
            no_campaign(db)
            if cg.load(db) != old:
                raise RuntimeError("Stored gain request changed")
            if plan != old:
                cg.replace(db, old, plan)
        emit("Persistent request confirmed. Starting CLOCKS.")
    finally:
        if not stopped:
            system("start")
    if stopped:
        system("start")
    wait_ready()
    verify(profile, expected=expected, restart=(action == "restart_check"))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    options = parser.add_mutually_exclusive_group()
    for name in ("apply", "restart-check", "verify"):
        options.add_argument("--" + name, dest="action", action="store_const", const=name.replace("-", "_"))
    action = parser.parse_args().action or "preview"
    with ExitStack() as stack:
        if action not in ("preview", "verify"):
            here = Path(__file__).resolve()
            for path in (here, here.with_name("clocks_start_audit.py")):
                if path.exists():
                    fd = stack.enter_context(path.open("rb"))
                    try:
                        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        raise RuntimeError(f"{path.name} is running. Let it finish or interrupt it first.") from None
        execute(action)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        emit(f"Gain check stopped. {exc}")
        raise SystemExit(1)
