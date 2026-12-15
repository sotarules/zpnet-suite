"""One-way handoff of the preceding fragment's Pi BME PD reading.

The acquisition worker never waits for the serial link. Only the newest
offer matters: the Teensy accepts it for exactly the next cut or not at all.
"""
import logging
import math
import threading

from zpnet.shared.photons_voltage import H10T_SOURCE


def pd_arguments(state, temperature):
    # _instantaneous_pd already requires aligned SYSTEM context and a fresh age.
    if temperature is None or not -40 <= temperature <= 85:
        return None
    pd = state["environment"]["pd"]
    if (pd["source"] != H10T_SOURCE or pd.get("stale") or pd["status"] != "OK"
            or pd["age_ms"] < 0):
        return None
    age_ms = math.ceil(pd["age_ms"] + state["context_timing"]["round_trip_ms"])
    if age_ms > 3000:
        return None
    instrument = state["photons"]
    return dict(seq=state["sequence"], generation=instrument["recovery"]["generation"],
                cut_ms=instrument["voltage_normalization"]["pd_cut_ms"],
                age_ms=age_ms, micro_c=round(temperature * 1_000_000))


class H10TFeed:
    def __init__(self, send):
        self.send = send
        self.failures = 0
        self.pending = None
        self.ready = threading.Condition()
        threading.Thread(target=self._run, name="photons-h10t", daemon=True).start()

    def offer(self, state, temperature):
        args = pd_arguments(state, temperature)
        with self.ready:
            self.pending = args
            self.ready.notify()

    def _run(self):
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.pending is not None)
                args, self.pending = self.pending, None
            self._deliver(args)

    def _deliver(self, args):
        try:
            reply = self.send(machine="TEENSY", subsystem="PHOTONS", command="H10T_PD",
                              args=args, retries=1, timeout_s=0.75)
            if not reply["success"] or reply["payload"]["status"] != "h10t_pd_queued":
                raise RuntimeError(reply)
            self.failures = 0
        except Exception as exc:
            # A lost reply is not proof of a lost sample. The next producer
            # witness, not this RPC, says which temperature was actually used.
            self.failures += 1
            if self.failures == 1 or self.failures % 60 == 0:
                logging.warning("PHOTONS H10T PD sequence %s unconfirmed: %s", args["seq"], exc)
