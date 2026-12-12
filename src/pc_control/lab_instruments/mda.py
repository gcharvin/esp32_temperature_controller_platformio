"""Software MDA engine extension for pymmcore-plus 0.19."""

from __future__ import annotations

from logging import getLogger
from math import isclose, isfinite
from threading import Event, Thread
from time import monotonic
from uuid import uuid4

from pymmcore_plus.mda import MDAEngine, SkipEvent

from .model import DeviceError, DeviceSession, Snapshot

logger = getLogger(__name__)


class TemperatureMDAEngine(MDAEngine):
    """Applies temperature setpoints and records a pre-exposure sample for each image."""

    def __init__(
        self, core, session: DeviceSession, *,
        tolerance_c: float = 0.3, stable_s: float = 12.0, timeout_s: float = 180.0,
        max_age_s: float = 2.5,
    ):
        super().__init__(core, use_hardware_sequencing=False)
        if not (all(isfinite(v) and v > 0 for v in (tolerance_c, timeout_s, max_age_s))
                and isfinite(stable_s) and 0 <= stable_s < timeout_s):
            raise ValueError("Invalid temperature tolerance, stability duration or timeout")
        self.session = session
        self.tolerance_c = tolerance_c
        self.stable_s = stable_s
        self.timeout_s = timeout_s
        self.max_age_s = max_age_s
        self._owner: str | None = None
        self._boot: str | None = None
        self._target: float | None = None
        self._thread: Thread | None = None
        self._done = Event()
        self.failure: DeviceError | None = None

    def setup_sequence(self, sequence):
        self.failure = None
        self._done.clear()
        self._boot = self._target = None
        summary = super().setup_sequence(sequence)
        owner = uuid4().hex
        state = self.session.claim(owner)
        self._owner = owner
        self._boot = state.boot_id
        self._checked(state)
        return summary

    def _checked(self, state: Snapshot) -> Snapshot:
        if self.failure:
            raise self.failure
        if self.mmcore.mda.status.cancel_requested:
            raise SkipEvent(num_frames=0, reason="Acquisition canceled while waiting for temperature stability")
        if not self._boot or state.boot_id != self._boot:
            raise DeviceError("The controller restarted during acquisition")
        age = state.age()
        if not state.measurement_valid or age is None or age > self.max_age_s:
            raise DeviceError("The temperature measurement is invalid or stale")
        if state.values.get("running") is not True or state.values.get("trial_active"):
            raise DeviceError("The PID must be actively regulating temperature")
        return state

    def _send(self, operation, **args):
        self.session.action(operation, owner=self._owner, token=self._owner, boot=self._boot, **args)

    def _heartbeat(self):
        while not self._done.wait(4):
            try:
                self._send("renew")
            except DeviceError as error:
                self.failure = error
                logger.error("Lost the temperature session during acquisition (%s)", error)
                self.mmcore.mda.cancel()
                return

    def _wait_until_stable(self):
        deadline = monotonic() + self.timeout_s
        since = last_sample = None
        while monotonic() < deadline:
            state = self._checked(self.session.read())
            actual = state.values.get("setpoint_c")
            if actual is None or not isclose(actual, self._target, abs_tol=0.01):
                raise DeviceError("The active setpoint changed")
            sample = state.sample_uptime_ms
            if sample is not None and (last_sample is None or sample > last_sample):
                if last_sample is not None and sample - last_sample > 1000 * self.max_age_s:
                    since = None
                last_sample = sample
                if abs(state.values["temperature_c"] - self._target) > self.tolerance_c:
                    since = None
                else:
                    since = sample if since is None else since
                    if sample - since >= 1000 * self.stable_s and monotonic() <= deadline:
                        return
            self._done.wait(0.25)
        raise DeviceError("The temperature did not stabilize before the timeout")

    def setup_event(self, event):
        if "temperature_c" in event.metadata:
            target = event.metadata["temperature_c"]
            if type(target) not in (int, float) or not isfinite(target):
                raise DeviceError("The temperature setpoint must be a finite number in °C")
            self._checked(self.session.read())
            # Keep the requested target for cleanup even if its acknowledgement times out.
            self._target = float(target)
            self._send("target", value=self._target)
            if self._thread is None:
                self._thread = Thread(target=self._heartbeat, name="thermal-lease", daemon=True)
                self._thread.start()
            self._wait_until_stable()
        super().setup_event(event)

    def exec_event(self, event):
        try:
            state = self._checked(self.session.read())
        except SkipEvent:
            return
        if self._target is not None:
            actual, measured = state.values.get("setpoint_c"), state.values["temperature_c"]
            if actual is None or not isclose(actual, self._target, abs_tol=0.01):
                raise DeviceError("The active setpoint changed")
            if abs(measured - self._target) > self.tolerance_c:
                raise DeviceError("Temperature left the tolerance band before exposure")
        for image, record, metadata in super().exec_event(event):
            metadata.setdefault("extra", {})["lab_temperature"] = {
                "device": self.session.device.name,
                "boot_id": state.boot_id,
                "sample_uptime_ms": state.sample_uptime_ms,
                "received_at_utc": state.received_at.isoformat(),
                "age_at_receipt_upper_bound_s": state.sample_age_s,
                "measurement_valid": state.measurement_valid,
                **{key: state.values.get(key) for key in ("temperature_c", "setpoint_c", "output_percent")},
            }
            yield image, record, metadata

    def teardown_sequence(self, sequence):
        try:
            self._done.set()
            if self._thread is not None:
                self._thread.join()
                self._thread = None
            if self._owner and self._target is not None:
                try:
                    self._send("release")
                except DeviceError as error:
                    logger.error("The controller did not confirm the setpoint release (%s)", error)
        finally:
            if self._owner:
                self.session.release(self._owner)
                self._owner = None
            super().teardown_sequence(sequence)
