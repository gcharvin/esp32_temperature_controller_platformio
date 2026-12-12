"""Client for the Windows instrument relay started by the desktop shortcut."""

import json
from pathlib import Path
import re
from time import monotonic
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from lab_instruments import DeviceError, Snapshot
from serial.tools.list_ports import comports

RELAY_FILE = Path("/run/lab-assistant/serial-relay.json")


def is_windows_port(port: str) -> bool:
    return re.fullmatch(r"COM[1-9][0-9]*", port) is not None


def relay_request(operation: str, data: dict | None = None):
    try:
        connection = json.loads(RELAY_FILE.read_text(encoding="utf-8"))
        request = Request(
            connection["url"] + "/" + operation,
            data=json.dumps(data, allow_nan=False).encode() if data is not None else None,
            headers={"Authorization": "Bearer " + connection["token"], "Content-Type": "application/json"},
        )
        timeout = 20 if operation == "wifi" else 9 if data is not None else 2
        with urlopen(request, timeout=timeout) as response:
            return json.load(response)
    except HTTPError as exc:
        try:
            error = json.load(exc).get("error")
        except (ValueError, AttributeError):
            error = None
        raise DeviceError(error or "The Windows serial relay rejected the request") from exc
    except (OSError, ValueError, KeyError) as exc:
        raise DeviceError("Windows serial relay unavailable. Open Lab Assistant from the Windows shortcut.") from exc


def available_serial_ports() -> dict:
    ports = [
        {"port": info.device, "description": info.description, "usb": info.vid is not None, "host": "Linux"}
        for info in sorted(comports())
        if info.vid is not None or info.device.startswith(("/dev/ttyUSB", "/dev/ttyACM", "/dev/ttyAMA"))
    ]
    if Path("/dev/lab-assistant").exists() and all(item["port"] != "/dev/lab-assistant" for item in ports):
        ports.insert(0, {"port": "/dev/lab-assistant", "description": "Mapped serial port", "usb": True, "host": "Linux"})
    try:
        windows_ports = relay_request("ports")
    except DeviceError:
        online = False
    else:
        online = True
        ports.extend({**port, "host": "Windows"} for port in windows_ports)
    ports.sort(key=lambda port: not port["usb"])
    return {"ports": ports, "windows_online": online}


def remote_snapshot(operation: str, connection: dict) -> Snapshot:
    started = monotonic()
    values = relay_request(operation, connection)
    age = values.get("sample_age_s")
    if age is not None:
        values["sample_age_s"] = age + (monotonic() - started)
    return Snapshot(**values)
