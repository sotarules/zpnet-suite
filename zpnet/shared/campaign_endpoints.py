"""Completed campaign endpoints for the live operator displays."""

import logging
import math
import threading
import time

from zpnet.processes.processes import send_command


class LastCompletedCampaign:
    """Read the latest completed endpoints without blocking a display refresh."""

    def __init__(self, subsystem):
        self.subsystem = subsystem
        self.row = None
        self.next_read = 0
        self.lock = threading.Lock()

    def remember_final(self, campaign):
        with self.lock:
            self.row = campaign

    def get(self):
        with self.lock:
            if time.monotonic() >= self.next_read:
                self.next_read = math.inf
                threading.Thread(target=self._refresh, daemon=True).start()
            return self.row

    def _refresh(self):
        try:
            response = send_command(machine="PI", subsystem=self.subsystem, command="LIST_CAMPAIGNS",
                                    args={"latest_closed": True}, retries=1)
            if response["success"]:
                rows = response["payload"]["campaigns"]
                row = rows[0] if len(rows) == 1 and not rows[0]["active"] else None
                with self.lock:
                    # FINAL can reach METRICS before PHOTONS commits its endpoints.
                    pending = self.row and self.row.get("final")
                    if not pending or (row and row["campaign_id"] >= self.row["campaign_id"]):
                        self.row = row
        except Exception:
            logging.exception("Could not read the last completed %s campaign", self.subsystem)
        finally:
            with self.lock:
                self.next_read = time.monotonic() + 5


last_tempest = LastCompletedCampaign("CLOCKS")
last_lantern = LastCompletedCampaign("PHOTONS")
