"""Static CLOCKS gain trial. Preview by default. All measurements go to stdout.

zt clocks_dac_gain
sudo -v
zt clocks_dac_gain --apply
zt clocks_dac_gain --verify
zt clocks_dac_gain --restart-check
zt clocks_dac_gain --rollback

Only the three mutating actions stop and start zpnet-clocks.service. Keep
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


def static(info):
    if (info["servo_mode"] != "OFF" or info["dither_operator_enabled"] is not False
            or info["realization_mode"] != "STATIC_ROUNDED"):
        raise RuntimeError("Need static CLOCKS with servo and dither already OFF")
    if info["i2c_bus"] != I2C_BUS_LEGACY or info["owner"] != "PI.CLOCKS":
        raise RuntimeError("Unexpected DAC ownership")
    codes = {}
    for name, address in ADDRESSES.items():
        lane = info[name]
        if (int(lane["address"], 16) != address or lane["request_pending"]
                or not lane["readback_valid"] or lane["readback_code"] != lane["hw_code"]):
            raise RuntimeError(f"Check {name} address, write state and readback")
        codes[name] = lane["hw_code"]
    return codes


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


def verify(plan, *, restart=False):
    with open_db() as db:
        durable = cg.load(db)
    expected = plan if plan.mode == cg.MIXED else None
    if durable != expected:
        raise RuntimeError("Unexpected stored CLOCKS gain request")
    info = rpc("DAC_INFO", {"read_inputs": True})
    codes = static(info)
    if info["gain_test"] != (expected.mode if expected else None):
        raise RuntimeError("The running gain profile differs from the persistent request")
    show(plan)
    for name in cg.LANES:
        lane = info[name]
        if (lane["output_gain"] != plan.gain(name) or lane["desired"] != plan.base(name)
                or codes[name] != plan.raw(name) or lane["input_code_now"] != plan.raw(name)
                or lane["nominal_v"] != 5 * plan.base(name) / 65536
                or lane["write_failures"]):
            raise RuntimeError(f"{name} verification failed: {lane}")
        emit(f"{name.upper()}   input register {lane['input_code_now']}   "
             f"successful code writes since launch {lane['write_successes']}")
        if restart and lane["write_attempts"]:
            raise RuntimeError(f"{name} needed a code write on the powered restart")
    emit("Verified stored settings and live input registers. Gain is commanded, VOUT is calculated.")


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
    if action == "verify":
        if old is None or old.mode != cg.MIXED:
            raise RuntimeError("No mixed gain trial is installed")
        running(False)
        return verify(old)

    with open_db() as db:
        no_campaign(db)
    stopped = service_state() in ("failed", "inactive")
    # Allow recovery of a staged request after an interrupted service startup.
    if stopped and old and action in ("apply", "rollback"):
        codes = None
    else:
        running(True)
        info = rpc("DAC_INFO")
        codes = static(info)
        if (info.get("gain_test") or None) != (old.mode if old else None):
            raise RuntimeError("Stored and running gain modes disagree. Inspect CLOCKS startup.")
        if old:
            if any(codes[name] != old.raw(name) for name in cg.LANES):
                raise RuntimeError("Running register codes differ from the gain request")
        elif any(info[name].get("output_gain", 2) != 2 for name in cg.LANES):
            raise RuntimeError("Expected original 2x service")

    if action in ("rollback", "restart_check") and not old:
        raise RuntimeError("No mixed gain trial is installed")
    if old and old.mode == cg.RETURN and action != "rollback":
        raise RuntimeError("A return to 2x is pending. Use --rollback.")
    plan = old or cg.GainPlan(cg.MIXED, **codes)
    if action == "rollback":
        plan = cg.GainPlan(cg.RETURN, old.ocxo1, old.ocxo2)
    if action == "preview":
        show(plan)
        emit("Already installed." if old else "Preview only. Use --apply to commission.")
        return
    if action == "apply" and old and not stopped:
        return verify(plan)

    show(plan)
    emit("Checking stopped hardware and durable state before commissioning.")
    try:
        if not stopped:
            system("stop")
        if service_state() not in ("inactive", "failed"):
            raise RuntimeError("CLOCKS service is not stopped")
        inputs = {name: read_input(I2C_BUS_LEGACY, addr) for name, addr in ADDRESSES.items()}
        if codes is not None and inputs != codes:
            raise RuntimeError(f"Physical inputs {inputs} differ from CLOCKS {codes}. No request saved.")
        plan.check_retained(inputs)
        with open_db() as db:
            no_campaign(db)
            if cg.load(db) != old:
                raise RuntimeError("Stored gain request changed")
            if plan != old:
                cg.replace(db, old, plan)
        emit("Persistent request confirmed. Starting CLOCKS.")
    finally:
        system("start")
    wait_ready()
    verify(plan, restart=(action == "restart_check"))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    options = parser.add_mutually_exclusive_group()
    for name in ("apply", "restart-check", "verify", "rollback"):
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
