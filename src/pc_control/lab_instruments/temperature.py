from __future__ import annotations

from math import exp, isfinite
from time import monotonic

from .model import DeviceError, Profile, Setting, Snapshot, Value

RATES = (9600, 19200, 38400, 57600, 115200, 230400)
FRAMES = ("8N1", "8E1", "8O1", "8N2")

BENCH = Profile(
    "Température · PID de banc",
    (
        Setting("setpoint", "Consigne mémorisée", "Contrôle", unit="°C", limits=(5, 39)),
        Setting("kp", "Gain proportionnel · Kp", "Contrôle", limits=(0, 20), stopped_only=True),
        Setting("ki", "Gain intégral · Ki", "Contrôle", limits=(0, 2), decimals=3, stopped_only=True),
        Setting("kd", "Gain dérivé · Kd", "Contrôle", limits=(0, 10), decimals=2, stopped_only=True),
        Setting("r25", "Résistance NTC à 25 °C", "Contrôle", unit="Ω", limits=(1000, 100000), decimals=0, stopped_only=True),
        Setting("beta", "Constante β", "Contrôle", "readonly", "K"),
        Setting("max_temperature", "Limite haute", "Contrôle", unit="°C", limits=(10, 40), stopped_only=True),
        Setting("enabled", "Autoriser la chauffe et le démarrage automatique", "Opération", "bool"),
        Setting("backlight", "LCD backlight", "Display", "bool"),
        Setting("ssid", "SSID de la station", "Réseau", "text"),
        Setting("password", "Mot de passe de la station", "Réseau", "secret"),
        Setting("ap_enabled", "Activer le point d’accès", "Réseau", "bool"),
        Setting("ap_ssid", "SSID du point d’accès", "Réseau", "text"),
        Setting("ap_password", "Mot de passe du point d’accès", "Réseau", "secret"),
        Setting("ap_channel", "Canal du point d’accès", "Réseau", "int", limits=(1, 11)),
        Setting("baud", "Débit série après redémarrage", "Réseau", "baud", choices=tuple(map(str, RATES))),
        Setting("framing", "Format série après redémarrage", "Réseau", "choice", choices=FRAMES),
        Setting("mqtt_enabled", "Activer MQTT (préférence mémorisée)", "Réseau", "bool"),
    ),
    pid_actions=True,
    acquisition=True,
    kind="temperature",
)

LEGACY = Profile(
    "Température · Arduino historique",
    (
        Setting("Setpoint", "Consigne", "Contrôle", unit="°C", limits=(20, 40)),
        Setting("Kp", "Gain proportionnel · Kp", "Contrôle", limits=(0, 100)),
        Setting("Ki", "Gain intégral · Ki", "Contrôle", limits=(0, 50)),
        Setting("Kd", "Gain dérivé · Kd", "Contrôle", limits=(0, 10)),
        Setting("resistorValue", "Résistance NTC à 25 °C", "Contrôle", unit="Ω", limits=(1000, 30000), decimals=0),
    ),
    kind="temperature",
)

BENCH_STREAM = Profile("Température · PID de banc (télémétrie seule)", kind="temperature")
ESPHOME = Profile("Température · ESPHome NTC (télémétrie seule)", kind="temperature")


class SimulatedTemperature:
    name = "Simulateur"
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

    def read(self) -> Snapshot:
        now = monotonic()
        if self._owner and now - self._renewed >= 15:
            self.action("stop")
        setpoint = self._target if self._target is not None else float(self.settings["setpoint"])
        preferred = setpoint if self.running else 23.0
        self._temperature += (preferred - self._temperature) * (1 - exp(-0.9 * (now - self._last)))
        self._last = now
        return Snapshot(
            dict(temperature_c=self._temperature, ambient_c=23.0, setpoint_c=setpoint,
                 output_percent=max(0.0, min((setpoint - self._temperature) * 2, 9.8)) if self.running else 0.0,
                 running=self.running, message="PID actif" if self.running else "PID arrêté",
                 network_notice=self._network_notice),
            dict(self.settings), True, "simulation", int(1000 * (now - self._start)), 0.0,
        )

    def write(self, key: str, value: Value) -> None:
        spec = next((item for item in self.profile.settings if item.key == key), None)
        if spec is None or spec.kind == "readonly":
            raise DeviceError("Paramètre indisponible")
        if spec.stopped_only and self.running:
            raise DeviceError("Arrêter le PID pour modifier ce réglage")
        if spec.limits and (type(value) not in (int, float) or not spec.limits[0] <= value <= spec.limits[1]):
            raise DeviceError("Valeur hors limites")
        if key == "setpoint" and value > self.settings["max_temperature"] - 1:
            raise DeviceError("Garder 1 °C sous la limite haute")
        if key == "max_temperature":
            self.settings["setpoint"] = min(self.settings["setpoint"], value - 1)
        if spec.group == "Réseau":
            self._network_notice = "Redémarrage requis pour appliquer la configuration réseau"
        if spec.kind == "secret":
            self.settings[key + "_set"] = bool(value)
        else:
            self.settings[key] = value
        if key == "enabled":
            self.running = bool(value)

    def action(self, operation: str, **args: Value) -> None:
        if operation == "stop":
            self.running = False
            self._target = self._owner = None
            return
        if operation == "start" and self.settings["enabled"]:
            self.running = True
            return
        if self._owner is not None and self._owner != args.get("token"):
            raise DeviceError("Acquisition déjà active")
        if operation == "release":
            self._owner = self._target = None
        elif operation == "renew" and self.running and self._owner is not None:
            self._renewed = monotonic()
        elif operation == "target" and self.running:
            value = float(args["value"])
            if not isfinite(value) or not 5 <= value <= self.settings["max_temperature"] - 1:
                raise DeviceError("Consigne hors limites")
            self._target = value
            self._owner = args["token"]
            self._renewed = monotonic()
        else:
            raise DeviceError("Commande indisponible")

    def close(self) -> None:
        pass
