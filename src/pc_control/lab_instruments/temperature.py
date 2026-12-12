from __future__ import annotations

from math import exp, isfinite
from time import monotonic

from .model import DeviceError, Profile, Setting, Snapshot, Value

RATES = (9600, 19200, 38400, 57600, 115200, 230400)
FRAMES = ("8N1", "8E1", "8O1", "8N2")

BENCH = Profile(
    "Temperature · Bench PID",
    (
        Setting("setpoint", "Saved setpoint", "Control", unit="°C", limits=(5, 39)),
        Setting("kp", "Proportional gain · Kp", "Control", limits=(0, 20), stopped_only=True),
        Setting("ki", "Integral gain · Ki", "Control", limits=(0, 2), decimals=3, stopped_only=True),
        Setting("kd", "Derivative gain · Kd", "Control", limits=(0, 10), decimals=2, stopped_only=True),
        Setting("r25", "NTC resistance at 25 °C", "Control", unit="Ω", limits=(1000, 100000), decimals=0, stopped_only=True),
        Setting("beta", "Beta coefficient", "Control", "readonly", "K"),
        Setting("max_temperature", "Upper temperature limit", "Control", unit="°C", limits=(10, 40), stopped_only=True),
        Setting("enabled", "Enable heating and automatic startup", "Operation", "bool"),
        Setting("backlight", "LCD backlight", "Display", "bool"),
        Setting("ssid", "Station SSID", "Network", "text"),
        Setting("password", "Station password", "Network", "secret"),
        Setting("ap_enabled", "Enable access point", "Network", "bool"),
        Setting("ap_ssid", "Access point SSID", "Network", "text"),
        Setting("ap_password", "Access point password", "Network", "secret"),
        Setting("ap_channel", "Access point channel", "Network", "int", limits=(1, 11)),
        Setting("baud", "Baud rate after restart", "Network", "baud", choices=tuple(map(str, RATES))),
        Setting("framing", "Serial framing after restart", "Network", "choice", choices=FRAMES),
        Setting("mqtt_enabled", "Enable MQTT (saved preference)", "Network", "bool"),
        Setting("ota_key", "Bench PID OTA key", "Network", "secret", stopped_only=True),
    ),
    pid_actions=True,
    acquisition=True,
    kind="temperature",
)

LEGACY = Profile(
    "Temperature · Legacy Arduino",
    (
        Setting("Setpoint", "Setpoint", "Control", unit="°C", limits=(20, 40)),
        Setting("Kp", "Proportional gain · Kp", "Control", limits=(0, 100)),
        Setting("Ki", "Integral gain · Ki", "Control", limits=(0, 50)),
        Setting("Kd", "Derivative gain · Kd", "Control", limits=(0, 10)),
        Setting("resistorValue", "NTC resistance at 25 °C", "Control", unit="Ω", limits=(1000, 30000), decimals=0),
    ),
    kind="temperature",
)

BENCH_STREAM = Profile("Temperature · Bench PID (read-only telemetry)", kind="temperature")
ESPHOME = Profile("Temperature · ESPHome NTC (read-only telemetry)", kind="temperature")


class _SimulatedTrial:
    """Generate the same sample records as the bench, at 20× wall-clock speed."""

    def __init__(self, temperature: float):
        self.started_at = monotonic()
        self.initial = temperature
        self.phase = "baseline"
        self.temperature = temperature
        self.duty = 0.0
        self._next_ms = 0
        self.lines = ["TUNE BEGIN"]

    def advance(self, now: float) -> None:
        if self.phase in ("complete", "failed"):
            return
        elapsed_ms = min(int((now - self.started_at) * 20000), 260000)
        while self._next_ms <= elapsed_ms:
            stamp = self._next_ms
            seconds = stamp / 1000
            on, off = max(0, seconds - 26), max(0, seconds - 146)
            self.temperature = self.initial + 4.706 * 0.55 * (exp(-off / 55) - exp(-on / 55))
            self.duty = 4.706 if 20000 <= stamp < 140000 else 0.0
            self.lines.append(f"TUNE SAMPLE,{stamp},{self.temperature:.3f},{self.duty:.3f}")
            self._next_ms += 250
        if elapsed_ms >= 260000:
            self.phase = "complete"
            self.lines.append("TUNE COMPLETE")
        else:
            self.phase = "baseline" if elapsed_ms < 20000 else "heating" if self.duty else "cooling"

    def cancel(self) -> None:
        self.phase = "failed"
        self.duty = 0
        self.lines.append("TUNE ERROR Trial cancelled")


class SimulatedTemperature:
    name = "Simulator"
    profile = BENCH

    def __init__(self):
        self.settings: dict[str, Value] = dict(
            setpoint=30.0, kp=3.0, ki=0.15, kd=0.0, r25=15000, beta=3920,
            max_temperature=40.0, enabled=True, backlight=True, ssid="", password_set=False,
            ap_enabled=False, ap_ssid="LabController", ap_password_set=False,
            ap_channel=1, baud=115200, framing="8N1", mqtt_enabled=False,
        )
        self.running = True
        self._start = self._last = monotonic()
        self._temperature = 24.0
        self._target: float | None = None
        self._owner: Value = None
        self._renewed = self._start
        self._network_notice: str | None = None
        self._trial: _SimulatedTrial | None = None
        self._trial_sequence = 0
        self._backup: dict[str, Value] | None = None

    @property
    def _trial_active(self) -> bool:
        return self._trial is not None and self._trial.phase in ("baseline", "heating", "cooling")

    def read(self) -> Snapshot:
        now = monotonic()
        if self._owner and now - self._renewed >= 15:
            self.action("stop")
        setpoint = self._target if self._target is not None else float(self.settings["setpoint"])
        preferred = setpoint if self.running else 23.0
        if self._trial_active:
            self._trial.advance(now)
            self.running = self._trial_active
            self._temperature = self._trial.temperature
        else:
            self._temperature += (preferred - self._temperature) * (1 - exp(-0.9 * (now - self._last)))
        self._last = now
        duty = max(0.0, min((setpoint - self._temperature) * 2, 9.8)) if self.running else 0.0
        if self._trial_active:
            duty = self._trial.duty
        trial_message = "Trial cancelled" if self._trial and self._trial.phase == "failed" else None
        return Snapshot(
            dict(temperature_c=self._temperature, ambient_c=23.0, setpoint_c=setpoint,
                 output_percent=duty, trial_active=self._trial_active,
                 trial_phase=self._trial.phase if self._trial else "idle",
                 trial_sequence=self._trial_sequence, trial_message=trial_message,
                 gain_backup=self._backup is not None,
                 running=self.running, message="PID running" if self.running else "PID stopped",
                 network_notice=self._network_notice),
            dict(self.settings), True, "simulation", int(1000 * (now - self._start)), 0.0,
            trial_log="\n".join(self._trial.lines) if self._trial else None,
        )

    def write(self, key: str, value: Value) -> None:
        if self._trial_active:
            raise DeviceError("Heat trial in progress")
        spec = next((item for item in self.profile.settings if item.key == key), None)
        if spec is None or spec.kind == "readonly":
            raise DeviceError("Setting unavailable")
        if spec.stopped_only and self.running:
            raise DeviceError("Stop the PID before changing this setting")
        if spec.limits and (type(value) not in (int, float) or not spec.limits[0] <= value <= spec.limits[1]):
            raise DeviceError("Value out of range")
        if key == "setpoint" and value > self.settings["max_temperature"] - 1:
            raise DeviceError("Keep the setpoint at least 1 °C below the upper limit")
        if key == "max_temperature":
            self.settings["setpoint"] = min(self.settings["setpoint"], value - 1)
        if spec.group == "Network":
            self._network_notice = "Restart to apply network settings"
        if spec.kind == "secret":
            self.settings[key + "_set"] = bool(value)
        else:
            self.settings[key] = value
        if key == "enabled":
            self.running = bool(value)

    def action(self, operation: str, **args: Value) -> None:
        if operation == "stop":
            if self._trial_active:
                self._trial.cancel()
            self.running = False
            self._target = self._owner = None
            return
        if operation == "start" and self.settings["enabled"] and not self._trial_active:
            self.running = True
            return
        if operation in ("trial_start", "trial_apply", "trial_restore"):
            self._calibrate(operation, args)
            return
        if self._owner is not None and self._owner != args.get("token"):
            raise DeviceError("An acquisition is already active")
        if operation == "release":
            self._owner = self._target = None
        elif operation == "renew" and self.running and self._owner is not None:
            self._renewed = monotonic()
        elif operation == "target" and self.running:
            value = float(args["value"])
            if not isfinite(value) or not 5 <= value <= self.settings["max_temperature"] - 1:
                raise DeviceError("Setpoint out of range")
            self._target = value
            self._owner = args["token"]
            self._renewed = monotonic()
        else:
            raise DeviceError("Command unavailable")

    def _calibrate(self, operation: str, args: dict[str, Value]) -> None:
        if self.running or self._owner or self._trial_active:
            raise DeviceError("Stop the PID before starting calibration or changing gains")
        fields = ("kp", "ki", "kd")
        if operation == "trial_start":
            if not self.settings["enabled"]:
                raise DeviceError("Enable heating before starting a heat trial")
            self._backup = {key: self.settings[key] for key in fields}
            self._trial_sequence += 1
            self._trial = _SimulatedTrial(self._temperature)
            self.running = True
        elif operation == "trial_restore":
            if self._backup is None:
                raise DeviceError("No saved PID gains")
            self.settings.update(self._backup)
        else:
            if (self._trial is None or self._trial.phase != "complete"
                    or args.get("trial_sequence") != self._trial_sequence
                    or args.get("boot") != "simulation"):
                raise DeviceError("These gains do not belong to the latest completed trial")
            gains = {key: args.get(key) for key in fields}
            for key, limit in zip(fields, (20, 2, 10)):
                value = gains[key]
                if type(value) not in (int, float) or not 0 <= value <= limit:
                    raise DeviceError("PID gain out of range")
            self.settings.update(gains)

    def close(self) -> None:
        pass
