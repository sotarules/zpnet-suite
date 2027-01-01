"""Commission a separate Peninsula HIGH1 profile using the live PHOTONS commands.

    zt photons_commission_415 --check
    zt photons_commission_415 --apply
    zt photons_commission_415 --verify

Only --apply changes settings. Rerun it after an interruption to continue from
the persisted stage. It never starts a stopped servo or resets a calibration.
"""
import argparse
from pathlib import Path
import sys
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

OLD, NEW = "DracV_341", "DracV_415"
TARGET = .415


def command(name, **args):
    from zpnet.processes.processes import send_command
    reply = send_command(machine="PI", subsystem="PHOTONS", command=name, args=args or None,
                         retries=1, timeout_s=10)
    if not reply["success"]:
        raise RuntimeError(f"{name} failed. {(reply.get('payload') or {}).get('error') or reply['message']}")
    return reply["payload"]


def ready(call, pause):
    # Only poll read-only requests during service startup.
    for _ in range(60):
        try:
            report = call("REPORT")
        except (OSError, RuntimeError):
            pause(3)
            continue
        lantern = report["lantern"]
        if lantern["active"] or lantern["closing_window_count"]:
            raise RuntimeError("Stop LANTERN and wait for closing windows.")
        if report["campaign_control_ready"]:
            drive = call("SERVO_INFO")
            if drive["status"] in ("FAULT", "PAUSED"):
                raise RuntimeError(f"SERVO-Q is {drive['status']}. Check servo_info.")
            # A full live window excludes the restored pre-restart LAP.
            if drive["enabled"] and drive["samples"] == drive["window_s"] and report["latest_photons"]:
                return
        pause(3)
    raise RuntimeError("Still waiting for live PHOTONS and the enabled servo. Check pc photons servo_info.")


def check_profile(name, model):
    target = .380 if name == OLD else TARGET
    if (model["sensor"] != "high1" or model.get("reference_policy") != "FIRST_PAIRED"
            or model["q_settings"]["threshold_mv"] != 341
            or model["settings"].get("drive") != "SERVO_Q" or model["settings"].get("target_q") != target):
        raise RuntimeError(f"{name} must use HIGH1, FIRST_PAIRED and 341 mV SERVO-Q at {target:.3f}.")


def commission(action, call=command, pause=time.sleep):
    print("Waiting for live PHOTONS with LANTERN stopped.", flush=True)
    ready(call, pause)
    selection = call("NOR14_CAL_INFO", profiles=1)
    sites = selection["sites"]
    if selection["profile"] not in (OLD, NEW) or sites.get(OLD) != "Peninsula":
        raise RuntimeError(f"Expected {OLD} or {NEW} at Peninsula.")
    if any(k.lower() == NEW.lower() and (k != NEW or v != "Peninsula") for k, v in sites.items()):
        raise RuntimeError(f"Check the existing {NEW} registration.")
    old = call("NOR14_CAL_INFO", profile=OLD)
    check_profile(OLD, old)
    if NEW in sites:
        check_profile(NEW, call("NOR14_CAL_INFO", profile=NEW))
    print(f"{OLD} Rev {old['revision']}   retained baseline {old['reference']['lap_ns']:.9f} ns", flush=True)

    # The wait for first evidence includes parking, a training minute and its confirmation.
    deadline = time.monotonic() + (1800 if action == "apply" else 180)
    previous = None
    while time.monotonic() < deadline:
        info = call("NOR14_CAL_INFO")
        name = info["profile"]
        servo = call("SERVO_INFO")
        rise = call("NOR14_RISE")
        if name not in (OLD, NEW) or info.get("mode") == "FROZEN":
            raise RuntimeError("Campaign or profile changed during commissioning.")
        if not servo["enabled"] or servo["threshold_mv"] != 341 or servo["target_q"] not in (.380, TARGET):
            raise RuntimeError("Expected enabled SERVO-Q at 341 mV with target 0.380 or 0.415.")
        if info.get("error"):
            raise RuntimeError(info["error"])
        model = info["model"]
        check_profile(name, model)
        if name == NEW and servo["target_q"] != TARGET:
            raise RuntimeError(f"Current servo target differs from {NEW}.")
        gate = info["gate"]
        lap = info.get("lap") or {}
        latest = info.get("latest") or {}
        state = (name, servo["target_q"], servo["status"], gate["reason"], gate.get("dwell_s", 0) // 30)
        if previous != state:
            print(f"{name} Rev {model['revision']}   Q {servo['target_q']:.3f} {servo['status']}   "
                  f"{gate['reason']}  dwell {gate.get('dwell_s', 0)} s", flush=True)
            previous = state
        if action == "check":
            return
        if latest.get("target_q") is None:
            if latest.get("status") == "STARTUP" or not latest:
                pause(2)
                continue
            raise RuntimeError("Restart PHOTONS with the profile-target patch before commissioning.")
        if name == NEW and not rise["requested"]:
            if (not rise["published"] and lap.get("profile") == NEW and lap.get("model") == "NOR14-HIGH1"
                    and lap.get("application") == "APPLIED" and lap.get("quality") != "PRIOR"
                    and lap.get("lap_ns") is not None and latest["target_q"] == TARGET):
                print(f"{NEW} Rev {lap['revision']}   NOR14-HIGH1 APPLIED   SERVO-Q 0.415   341 mV\n"
                      f"Baseline {model['reference']['lap_ns']:.9f} ns   wF {lap['fall_weight']:.6f}   "
                      f"LAP {lap['lap_ns']:.6f} ns")
                return
        elif action == "verify":
            raise RuntimeError(f"{NEW} is not applied. Run --apply to continue commissioning.")
        elif name == OLD and not rise["requested"]:
            print("Selecting paired rise for training.", flush=True)
            call("NOR14_RISE", enable=1)
        elif rise["published"] and name == OLD:
            if servo["target_q"] == .380:
                print("Saving target 0.415. PROFILE_MISMATCH is expected until selection.", flush=True)
                call("SERVO_TARGET", target_q=TARGET)
            elif servo["status"] == "LOCKED":
                print(f"Selecting {NEW} at Peninsula. Waiting for parked learning.", flush=True)
                call("SET_CALIBRATION", profile=NEW, site="Peninsula", sensor="high1", lap="FIRST_PAIRED")
        elif rise["published"] and name == NEW:
            bg = latest.get("background") or {}
            if bg.get("error"):
                raise RuntimeError(bg["error"])
            if (model["reference"] and bg.get("profile") == NEW
                    and bg["high1_nodes"] + bg["high1_provisional"] > 0
                    and (bg.get("high1") or {}).get("lap_ns") is not None):
                print("HIGH1 has a reference and a measured curve. Saving AUTO.", flush=True)
                call("NOR14_RISE", enable=0)
        pause(5)
    raise RuntimeError("Still waiting. Check servo_info and nor14_cal_info. Rerun --apply to resume.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group(required=True)
    for action in ("check", "apply", "verify"):
        group.add_argument("--" + action, action="store_const", const=action, dest="action")
    try:
        commission(parser.parse_args().action)
    except KeyboardInterrupt:
        print("Stopped. Saved settings remain in place. Rerun --apply to continue.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
