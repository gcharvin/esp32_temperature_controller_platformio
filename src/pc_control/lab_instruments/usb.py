from __future__ import annotations

import json
import re
from math import isclose, isfinite
from time import monotonic, time

import serial

from .model import DeviceError, DeviceTimeout, Snapshot, Value
from .temperature import BENCH, BENCH_STREAM, ESPHOME, LEGACY

USB_PROFILES = {"bench": BENCH, "legacy": LEGACY, "esphome": ESPHOME}
PC_SYNC_INTERVAL = 10.0
NUMBER = r"[-+\w.]+"
BENCH_LINE = re.compile(
    rf"^(\d+) ms NTC=({NUMBER}) C cible=({NUMBER}) C demande=({NUMBER}) % (.+)$"
)


def _number(value: Value) -> float | None:
    if type(value) not in (str, int, float):
        return None
    try:
        numeric = float(value)
    except ValueError:
        return None
    return numeric if isfinite(numeric) else None


def decode_stream(line: str, mode: str) -> Snapshot | None:
    if mode == "bench":
        match = BENCH_LINE.fullmatch(line)
        if match:
            stamp, temp, target, duty, message = match.groups()
            measured = _number(temp)
            if measured is not None and (measured < 5 or message == "Stale temperature"):
                measured = None
            return Snapshot(
                dict(temperature_c=measured, setpoint_c=_number(target), output_percent=_number(duty),
                     message=message, running=message == "PID running" or message.startswith("Trial")),
                measurement_valid=measured is not None, sample_uptime_ms=int(stamp),
            )
    elif mode == "legacy" and line.startswith("Setpoint:"):
        fields = {}
        for field in line.split(","):
            key, _, value = field.partition(":")
            fields[key.strip()] = _number(value.strip())
        if fields.keys() >= {"Input", "Output", "Setpoint", "Kp", "Ki", "Kd", "resistorValue"}:
            output = fields["Output"]
            return Snapshot(
                dict(temperature_c=fields["Input"], setpoint_c=fields["Setpoint"],
                     output_percent=output * 100 / 255 if output is not None else None,
                     message="Arduino historique · validité de sonde non publiée"),
                {spec.key: fields[spec.key] for spec in LEGACY.settings},
                measurement_valid=fields["Input"] is not None and fields["Input"] > 0,
            )
    elif mode == "esphome":
        packet = _object(line)
        if packet.get("type") == "ntc_sample":
            measured = _number(packet.get("temperature_c"))
            valid = packet.get("measurement_valid") is True and measured is not None
            return Snapshot(
                dict(temperature_c=measured if valid else None, ntc_mv=_number(packet.get("ntc_mv")),
                     message="Sonde valide" if valid else "Mesure NTC invalide"),
                measurement_valid=valid, boot_id=packet.get("boot_id"),
                sample_uptime_ms=packet.get("sample_uptime_ms"),
            )
    return None


def _object(line: str) -> dict:
    if line.startswith("{"):
        try:
            result = json.loads(line)
            if isinstance(result, dict):
                return result
        except ValueError:
            pass
    return {}


class SerialTemperature:
    def __init__(self, port: str, mode: str, baud: int, framing: str):
        self.name = port
        self.profile = USB_PROFILES[mode]
        self._mode = mode
        self._counter = 0
        self._next_pc_sync = 0.0
        self._pc_announced = False
        self._boot: str | None = None
        self._buffer = bytearray()
        self._discard = False
        self._timeout = 2.8
        self._serial = serial.Serial(
            baudrate=baud, bytesize=8, parity=framing[1], stopbits=int(framing[2]),
            timeout=0.07, write_timeout=0.5,
        )
        self._serial.port = port
        self._serial.dtr = self._serial.rts = False
        try:
            self._serial.open()
            self._read_stream()
            if mode == "bench":
                self._sync_pc_link()
                try:
                    self._read_rpc()
                except DeviceTimeout:
                    self.profile = BENCH_STREAM
        except (OSError, DeviceError) as error:
            self.close()
            raise DeviceError(f"{port} · {error}") from error

    def _lines(self):
        deadline = monotonic() + self._timeout
        while monotonic() < deadline:
            try:
                part = self._serial.read_until(b"\n", size=2048)
            except OSError as error:
                raise DeviceError(f"Liaison série interrompue · {self.name}") from error
            if len(self._buffer) + len(part) > 2048:
                self._buffer.clear()
                self._discard = True
            complete = part.endswith(b"\n")
            if self._discard:
                self._discard = not complete
                continue
            self._buffer.extend(part)
            if complete:
                line = self._buffer.decode("utf-8", errors="replace").strip()
                self._buffer.clear()
                yield line

    def _send(self, payload: str) -> None:
        try:
            self._serial.write(payload.encode("utf-8") + b"\n")
        except OSError as error:
            raise DeviceError("Écriture série interrompue. Relire l’état du contrôleur.") from error

    def _read_stream(self) -> Snapshot:
        try:
            self._serial.reset_input_buffer()
        except OSError as error:
            raise DeviceError("Liaison série interrompue") from error
        self._buffer.clear()
        self._discard = False
        for line in self._lines():
            state = decode_stream(line, self._mode)
            if state is not None:
                return state
        raise DeviceTimeout("Aucune trame du profil sélectionné. Vérifier le port, le débit et le format.")

    def _sync_pc_link(self) -> None:
        now = monotonic()
        if self._mode != "bench" or now < self._next_pc_sync:
            return
        self._send(f"TIME {int(time())}")
        self._send("LINK PC")
        self._pc_announced = True
        self._next_pc_sync = now + PC_SYNC_INTERVAL

    def _rpc(self, operation: str, **fields: Value) -> dict:
        self._counter = self._counter % 0xffffffff + 1
        request = dict(pc=1, id=self._counter, op=operation)
        request.update(fields)
        payload = json.dumps(request, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
        if len(payload.encode("utf-8")) >= 384:
            raise DeviceError("Commande série trop longue")
        self._send(payload)
        for line in self._lines():
            reply = _object(line)
            if reply.get("pc") != 1 or reply.get("id") != self._counter:
                continue
            if reply.get("ok") is not True:
                raise DeviceError(reply.get("error", "Commande refusée"))
            result = reply.get("result", {})
            if not isinstance(result, dict):
                raise DeviceError("Réponse série incorrecte")
            return result
        message = "Aucun retour du contrôleur. Relire son état avant une nouvelle commande."
        raise DeviceTimeout(message)

    def _read_rpc(self) -> Snapshot:
        started = monotonic()
        packet = self._rpc("state")
        values = packet.get("values")
        settings = packet.get("settings")
        boot = packet.get("boot_id")
        sample = packet.get("sample_uptime_ms")
        now = packet.get("uptime_ms")
        if not (
            isinstance(values, dict) and isinstance(settings, dict) and isinstance(boot, str)
            and all(type(value) is int and 0 <= value <= 0xffffffff for value in (sample, now))
        ):
            raise DeviceError("État série incomplet")
        self._boot = boot
        age = ((now - sample) & 0xffffffff) / 1000 + monotonic() - started
        for key in ("temperature_c", "ambient_c", "setpoint_c", "output_percent"):
            values[key] = _number(values.get(key))
        valid = packet.get("measurement_valid") is True and values["temperature_c"] is not None
        if not valid:
            values["temperature_c"] = None
        return Snapshot(values, settings, valid, boot, sample, age)

    def read(self) -> Snapshot:
        self._sync_pc_link()
        return self._read_rpc() if self.profile is BENCH else self._read_stream()

    def write(self, key: str, value: Value) -> None:
        if self.profile is BENCH:
            if type(value) is float and not isfinite(value):
                raise DeviceError("Valeur hors limites")
            self._rpc("set", key=key, value=value, boot_id=self._boot)
            return
        number = _number(value)
        if self.profile is not LEGACY or not any(
            key == item.key and number is not None and item.limits[0] <= number <= item.limits[1]
            for item in LEGACY.settings
        ):
            raise DeviceError("Paramètre indisponible ou hors limites")
        self._send(f"{key}:{number:.6f}")
        prefix = f"Parameter {key} updated to "
        for line in self._lines():
            if line.startswith(prefix):
                confirmed = _number(line[len(prefix):])
                if confirmed is not None and isclose(confirmed, number, abs_tol=0.005001):
                    return
                raise DeviceError("Valeur confirmée différente de la demande")
            if line.startswith(f"Value outside bounds for {key} "):
                raise DeviceError("Valeur hors limites")
        raise DeviceTimeout("Aucune confirmation du réglage. Relire l’état du contrôleur.")

    def action(self, operation: str, **args: Value) -> None:
        if self.profile is not BENCH:
            raise DeviceError("Commande indisponible pour ce firmware")
        boot = args.pop("boot", self._boot)
        token = args.pop("token", None)
        if token is not None:
            args["owner"] = token
        self._rpc(operation, boot_id=boot, **args)

    def close(self) -> None:
        try:
            if self._pc_announced and self._serial.is_open:
                self._send("LINK PC OFF")
        except DeviceError:
            # The controller expires the session if USB has already been unplugged.
            pass
        finally:
            self._serial.close()
