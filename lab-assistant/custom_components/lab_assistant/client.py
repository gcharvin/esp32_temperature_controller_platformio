"""Use the same headless instrument drivers as the Qt console."""

from collections.abc import Mapping
from typing import Any

from homeassistant.const import CONF_PORT
from lab_instruments import DeviceError, DeviceSession, Snapshot
from lab_instruments.commands import write_setting
from lab_instruments.temperature import SimulatedTemperature
from lab_instruments.usb import SerialTemperature, save_station_wifi

from .const import CONF_BAUD, CONF_FRAMING, CONF_SOURCE, SOURCE_SERIAL, SOURCE_SIMULATOR
from .serial_relay import is_windows_port, relay_request, remote_snapshot


class InstrumentClient:
    def __init__(self, config: Mapping[str, Any]) -> None:
        self._config = config
        self._session: DeviceSession | None = None
        self._remote = None
        self._remote_open = False
        if config[CONF_SOURCE] == SOURCE_SERIAL and is_windows_port(config[CONF_PORT]):
            self._remote = {key: config[key] for key in (CONF_PORT, CONF_BAUD, CONF_FRAMING)}

    def read(self) -> Snapshot:
        if self._remote is not None:
            self._remote_open = False
            state = remote_snapshot("read", self._remote)
            self._remote_open = True
            return state
        if self._session is None:
            if self._config[CONF_SOURCE] == SOURCE_SIMULATOR:
                device = SimulatedTemperature()
            else:
                device = SerialTemperature(
                    self._config[CONF_PORT], "bench", self._config[CONF_BAUD], self._config[CONF_FRAMING]
                )
            self._session = DeviceSession(device)
        try:
            return self._session.read()
        except (DeviceError, OSError):
            self.close()
            raise

    def set_setting(self, key: str, value) -> Snapshot:
        if self._remote_open:
            return remote_snapshot("setting", {**self._remote, "key": key, "value": value})
        if self._session is None:
            raise DeviceError("The controller is disconnected")
        return write_setting(self._session, key, value)

    def pid_command(self, operation: str) -> Snapshot:
        if self._remote_open:
            return remote_snapshot("pid", {**self._remote, "action": operation})
        if self._session is None:
            raise DeviceError("The controller is disconnected")
        self._session.action(operation)
        return self._session.read()

    def save_wifi(self, ssid: str, password: str) -> Snapshot:
        if self._remote_open:
            return remote_snapshot("wifi", {**self._remote, "ssid": ssid, "password": password})
        if self._session is None:
            raise DeviceError("Connect the instrument over USB and try again.")
        return save_station_wifi(self._session, ssid, password)

    def network_command(self, command: str) -> dict:
        if self._remote_open:
            return relay_request("network", {**self._remote, "command": command})
        if self._session is None:
            raise DeviceError("Connect the instrument over USB and try again.")
        return self._session.action(command) or {}

    def close(self) -> None:
        if self._remote_open:
            self._remote_open = False
            try:
                relay_request("close", self._remote)
            except DeviceError:
                # The relay also releases an idle port if it cannot be reached.
                pass
        session, self._session = self._session, None
        if session is not None:
            session.close()
