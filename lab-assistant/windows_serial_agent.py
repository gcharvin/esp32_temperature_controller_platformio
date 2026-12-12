"""Expose the instrument driver's operations to the local Home Assistant container."""

import argparse
from hmac import compare_digest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from math import isfinite
from pathlib import Path
import re
import secrets
import sys
from threading import Lock, Thread
from time import monotonic, sleep

from serial.tools.list_ports import comports

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pc_control"))
from lab_instruments import DeviceError, DeviceSession
from lab_instruments.commands import write_setting
from lab_instruments.temperature import FRAMES, RATES
from lab_instruments.usb import SerialTemperature, WIFI_OPERATIONS, save_station_wifi


class SerialPorts:
    def __init__(self):
        self.lock = Lock()
        self.sessions = {}

    @staticmethod
    def discover():
        return [
            {"port": info.device, "description": info.description, "usb": info.vid is not None}
            for info in sorted(comports())
        ]

    def command(self, operation, data):
        port, baud, framing = (data.get(key) for key in ("port", "baud", "framing"))
        if (not isinstance(port, str) or re.fullmatch(r"COM[1-9][0-9]*", port) is None
                or type(baud) is not int or baud not in RATES or framing not in FRAMES):
            raise DeviceError("Invalid Windows serial port or settings")

        with self.lock:
            if operation == "close":
                self._close(port)
                return {}
            configuration = (baud, framing)
            cached = self.sessions.get(port)
            if cached and cached[0] != configuration:
                raise DeviceError(f"{port} is already in use with different serial settings")
            if operation in {"setpoint", "setting", "pid", "network"} and cached is None:
                raise DeviceError("The controller is disconnected. Read it again before sending a command.")
            if cached:
                session = cached[1]
            else:
                if not any(item["port"] == port for item in self.discover()):
                    raise DeviceError(f"{port} is no longer available on Windows")
                session = DeviceSession(SerialTemperature(port, "bench", baud, framing))
            self.sessions[port] = (configuration, session, monotonic())

            if operation == "setpoint":
                value = data.get("value")
                if type(value) not in (int, float) or not isfinite(value):
                    raise DeviceError("Invalid setpoint")
                state = session.write("setpoint", value)
            elif operation == "setting":
                state = write_setting(session, data.get("key"), data.get("value"))
            elif operation == "pid":
                action = data.get("action")
                if action not in ("start", "stop") or not session.device.profile.pid_actions:
                    raise DeviceError("PID command unavailable.")
                session.action(action)
                state = session.read()
            elif operation == "wifi":
                state = save_station_wifi(session, data.get("ssid"), data.get("password"))
            elif operation == "network":
                command = data.get("command")
                if command not in WIFI_OPERATIONS:
                    raise DeviceError("Unsupported Wi-Fi command.")
                return session.action(command) or {}
            else:
                try:
                    state = session.read()
                except (DeviceError, OSError):
                    self._close(port)
                    raise
            return {
                "values": state.values,
                "settings": {
                    key: state.settings[key]
                    for spec in session.device.profile.settings
                    for key in (spec.key + "_set" if spec.kind == "secret" else spec.key,)
                    if key in state.settings
                },
                "measurement_valid": state.measurement_valid,
                "boot_id": state.boot_id,
                "sample_uptime_ms": state.sample_uptime_ms,
                "sample_age_s": state.age(),
            }

    def _close(self, port):
        cached = self.sessions.pop(port, None)
        if cached:
            cached[1].close()

    def reap_idle(self):
        while True:
            sleep(5)
            with self.lock:
                expired = [port for port, (_, _, touched) in self.sessions.items() if monotonic() - touched > 20]
                for port in expired:
                    try:
                        self._close(port)
                    except (DeviceError, OSError):
                        pass


class Handler(BaseHTTPRequestHandler):
    def log_message(self, _format, *_args):
        pass

    def _reply(self, status, data):
        body = json.dumps(data, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _authorized(self):
        if compare_digest(self.headers.get("Authorization", "").encode(), self.server.authorization):
            return True
        self._reply(401, {"error": "Invalid serial relay credentials"})
        return False

    def do_GET(self):
        if not self._authorized():
            return
        if self.path == "/ports":
            self._reply(200, self.server.ports.discover())
        else:
            self._reply(404, {"error": "Unknown relay operation"})

    def do_POST(self):
        if not self._authorized():
            return
        operation = self.path.removeprefix("/")
        if operation not in {"read", "setpoint", "setting", "pid", "wifi", "network", "close"}:
            self._reply(404, {"error": "Unknown relay operation"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 2048:
                raise ValueError
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError
        except ValueError:
            self._reply(400, {"error": "Invalid relay request"})
            return
        try:
            result = self.server.ports.command(operation, data)
        except (DeviceError, OSError) as exc:
            self._reply(409, {"error": str(exc)})
        else:
            self._reply(200, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", required=True, help="Windows address of the WSL virtual adapter")
    parser.add_argument("--runtime", required=True, type=Path)
    args = parser.parse_args()
    token = secrets.token_urlsafe(32)
    with ThreadingHTTPServer((args.bind, 18125), Handler) as server:
        server.authorization = f"Bearer {token}".encode()
        server.ports = SerialPorts()
        args.runtime.mkdir(parents=True, exist_ok=True)
        temp = args.runtime / "serial-relay.tmp"
        temp.write_text(json.dumps({"url": f"http://{args.bind}:18125", "token": token}), encoding="utf-8")
        temp.replace(args.runtime / "serial-relay.json")
        Thread(target=server.ports.reap_idle, daemon=True).start()
        server.serve_forever()


if __name__ == "__main__":
    main()
