"""
ZPNet Choosenet Network Healer

Preserve an associated Wi-Fi network with an IPv4 default gateway, even if
there is no Internet service. The gateway can be a home router or a phone
hotspot: a local laptop-to-Pi SSH connection must not be disrupted because
an external ping fails.

If Wi-Fi loses its route, confirm the loss after a short settling interval.
Motion at either end of that interval vetoes network selection for this
attempt. A stranded Pi without GNSS can still recover its network.

Author: The Mule
"""

import logging
import math
import subprocess
import time

from zpnet.processes.processes import send_command
from zpnet.shared.logger import setup_logging
from zpnet.shared.events import create_event
from zpnet.shared.constants import (
    CHOOSENET_PATH,
    CHOOSENET_RETRY_INTERVAL_S,
)

# ---------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------
def get_ssid() -> str:
    """Return the currently associated Wi-Fi SSID, or empty string if none."""
    try:
        result = subprocess.run(
            ["iwgetid", "-r"],
            capture_output=True,
            check=True,
            text=True,
        )
        return result.stdout.strip()
    except subprocess.CalledProcessError:
        return ""


GATEWAY_CONFIRM_DELAY_S = 10
MOVING_MPH = 0.5
MAX_FIX_AGE_S = 3.0


def moving() -> bool:
    """Use the local receiver's measured speed, independent of site and campaign."""
    try:
        # REPORT can briefly omit navigation between RMC and GNS. Our two
        # gateway checks are an integer number of receiver seconds apart.
        for attempt in range(2):
            if attempt:
                time.sleep(0.2)
            report = send_command(machine="PI", subsystem="GNSS", command="REPORT",
                                  retries=1, timeout_s=1.0)
            if not report["success"]:
                return False
            nav = report["payload"].get("navigation")
            if nav:
                break
        else:
            return False
        age, knots = nav["oldest_age_s"], nav["speed_knots"]
        return (type(age) in (int, float) and 0 <= age <= MAX_FIX_AGE_S
                and type(knots) in (int, float) and math.isfinite(knots)
                and knots * (1852 / 1609.344) >= MOVING_MPH)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, AttributeError, OverflowError):
        # The GNSS process may be starting, offline or between fixes.
        return False


def wifi_gateway_available() -> bool:
    """A Wi-Fi association with a default IPv4 gateway is locally usable.

    Neither a remote host nor an SSH client is required. Match the route to
    the actual associated Wi-Fi interface so Ethernet/VPN routes cannot
    falsely suppress recovery of a disconnected hotspot.
    """
    association = subprocess.run(
        ["iwgetid"], capture_output=True, text=True,
    )
    if association.returncode != 0:
        return False

    interface = association.stdout.split(maxsplit=1)[0]
    route = subprocess.run(
        ["ip", "-4", "route", "show", "default", "dev", interface],
        capture_output=True, check=True, text=True,
    )
    return any(line.startswith("default via ") for line in route.stdout.splitlines())


def run_choosenet() -> tuple[bool, str]:
    """Run choosenet.sh and return (success, stdout)."""
    try:
        result = subprocess.run(
            [CHOOSENET_PATH],
            capture_output=True,
            text=True,
            timeout=30,
        )
        stdout = (result.stdout or "").strip()
        stderr = (result.stderr or "").strip()

        logging.info(f"[choosenet] script stdout: {stdout}")
        if stderr:
            logging.info(f"[choosenet] script stderr: {stderr}")

        return result.returncode == 0, stdout

    except Exception as e:
        logging.error(f"[choosenet] failed to invoke choosenet.sh: {e}")
        return False, str(e)


# ---------------------------------------------------------------------
# Main Loop
# ---------------------------------------------------------------------
def run() -> None:
    """
    Main daemon loop for the ZPNet choosenet module.
    Never exits. Logs all retries, delays, and script invocations.

    Emits:
        CHOOSENET_SUCCESS when choosenet.sh repairs connectivity.
    """
    logging.info("🚀 ZPNet Choosenet Network Healer started")

    previous_ssid = get_ssid()

    while True:
        # Step 1 — a local Wi-Fi gateway is sufficient, Internet or not.
        if wifi_gateway_available():
            previous_ssid = get_ssid()
            logging.info(f"✅ Wi-Fi gateway available on SSID '{previous_ssid}'.")
            time.sleep(CHOOSENET_RETRY_INTERVAL_S)
            continue

        # Don't lose a motion observation if GNSS drops out during DHCP.
        moving_at_loss = moving()
        logging.warning(
            f"⚠️ No Wi-Fi default gateway on SSID '{previous_ssid}'; "
            f"rechecking in {GATEWAY_CONFIRM_DELAY_S}s before recovery."
        )
        time.sleep(GATEWAY_CONFIRM_DELAY_S)
        if wifi_gateway_available():
            previous_ssid = get_ssid()
            logging.info(f"✅ Wi-Fi gateway recovered on SSID '{previous_ssid}'.")
            time.sleep(CHOOSENET_RETRY_INTERVAL_S)
            continue

        # Also catch a departure during the wait. Skip the entire script,
        # including any wpa_supplicant teardown, until the next normal check.
        if moving_at_loss or moving():
            logging.info("[choosenet] GNSS motion detected, leaving Wi-Fi alone. "
                         "Rechecking in %ds.", CHOOSENET_RETRY_INTERVAL_S)
            time.sleep(CHOOSENET_RETRY_INTERVAL_S)
            continue

        logging.warning(
            f"🚨 No usable Wi-Fi gateway for SSID '{previous_ssid}'. "
            "Attempting network selection..."
        )

        # Step 2 — attempt healing
        success, output = run_choosenet()

        # Step 3 — post-healing evaluation
        if success:
            new_ssid = get_ssid()
            logging.info(f"🛠️ choosenet.sh reported success — SSID now '{new_ssid}'")

            payload = {
                "previous_ssid": previous_ssid or "UNKNOWN",
                "new_ssid": new_ssid or "UNKNOWN",
                "script_output": output or "",
            }

            try:
                create_event("CHOOSENET_SUCCESS", payload)
                logging.info("📡 CHOOSENET_SUCCESS event emitted.")
            except Exception as e:
                logging.warning(f"⚠️ Failed to emit CHOOSENET_SUCCESS: {e}")

            previous_ssid = new_ssid

        else:
            logging.warning("💥 choosenet.sh failed — will retry regardless")

        time.sleep(CHOOSENET_RETRY_INTERVAL_S)


# ---------------------------------------------------------------------
# Bootstrap
# ---------------------------------------------------------------------
def bootstrap() -> None:
    """Setup logging and enter daemon loop."""
    setup_logging()
    run()
