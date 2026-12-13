"""Poll and command each instrument through one shared serial session."""

from asyncio import Lock
from datetime import timedelta
import logging

from homeassistant.config_entries import ConfigEntry
from homeassistant.const import CONF_ENTITY_ID
from homeassistant.core import HomeAssistant
from homeassistant.exceptions import HomeAssistantError
from homeassistant.helpers.device_registry import DeviceInfo
from homeassistant.helpers.update_coordinator import DataUpdateCoordinator, UpdateFailed
from lab_instruments import DeviceError, Snapshot
from lab_instruments.temperature import BENCH

from .client import InstrumentClient
from .const import CONF_SOURCE, DOMAIN, SOURCE_ESPHOME, SOURCE_SERIAL
from .esphome import set_temperature, temperature_sample

_LOGGER = logging.getLogger(__name__)


class InstrumentCoordinator(DataUpdateCoordinator[Snapshot]):
    def __init__(self, hass: HomeAssistant, entry: ConfigEntry) -> None:
        super().__init__(
            hass, _LOGGER, config_entry=entry, name=entry.title, update_interval=timedelta(seconds=2)
        )
        self.esphome_entity = entry.data.get(CONF_ENTITY_ID) if entry.data[CONF_SOURCE] == SOURCE_ESPHOME else None
        self.client = None if self.esphome_entity else InstrumentClient(entry.data)
        self.is_serial = entry.data[CONF_SOURCE] == SOURCE_SERIAL
        self.lock = Lock()
        self.device_id = entry.unique_id or entry.entry_id
        self.device_info = DeviceInfo(identifiers={(DOMAIN, self.device_id)}, name=entry.title)

    async def _async_update_data(self) -> Snapshot:
        async with self.lock:
            try:
                if self.esphome_entity:
                    return temperature_sample(self.hass, self.esphome_entity)
                return await self.hass.async_add_executor_job(self.client.read)
            except (DeviceError, OSError) as exc:
                raise UpdateFailed(str(exc)) from exc

    @property
    def settings(self):
        return (
            spec for spec in BENCH.settings
            if (f"{spec.key}_set" if spec.kind == "secret" else spec.key) in self.data.settings
        )

    @property
    def pid_supported(self) -> bool:
        return "enabled" in self.data.settings and "running" in self.data.values

    async def async_set_setting(self, key: str, value) -> None:
        async with self.lock:
            if not self.last_update_success or (self.esphome_entity and key != "setpoint"):
                raise HomeAssistantError("The instrument is unavailable.")
            if any(spec.key == key and spec.stopped_only for spec in self.settings) and self.data.values.get("running"):
                raise HomeAssistantError("Stop the PID before changing this setting.")
            try:
                if self.esphome_entity:
                    state = await set_temperature(self.hass, self.esphome_entity, float(value))
                else:
                    state = await self.hass.async_add_executor_job(self.client.set_setting, key, value)
            except (DeviceError, OSError) as exc:
                raise HomeAssistantError(str(exc)) from exc
            self.async_set_updated_data(state)

    async def async_pid_command(self, command: str) -> None:
        async with self.lock:
            if not self.pid_supported or not self.last_update_success:
                raise HomeAssistantError("The PID is unavailable.")
            try:
                state = await self.hass.async_add_executor_job(self.client.pid_command, command)
            except (DeviceError, OSError) as exc:
                raise HomeAssistantError(str(exc)) from exc
            self.async_set_updated_data(state)

    @property
    def wifi_supported(self) -> bool:
        return self.is_serial and self.data is not None and {"ssid", "password_set"} <= self.data.settings.keys()

    async def async_save_wifi(self, ssid: str, password: str) -> None:
        async with self.lock:
            if not self.wifi_supported or not self.last_update_success:
                raise DeviceError("Connect the instrument over USB and try again.")
            state = await self.hass.async_add_executor_job(self.client.save_wifi, ssid, password)
            self.async_set_updated_data(state)

    async def async_network_command(self, command: str) -> dict:
        async with self.lock:
            if not self.wifi_supported or not self.last_update_success:
                raise DeviceError("Connect the instrument over USB and try again.")
            if self.data.values.get("wifi_tools") is not True:
                raise DeviceError("This firmware requires a USB update for Wi-Fi scanning and remote restart.")
            boot_id = self.data.boot_id
            result = await self.hass.async_add_executor_job(self.client.network_command, command)
            return {"previous_boot_id": boot_id} if command == "restart" else result

    async def async_close(self) -> None:
        if self.client is not None:
            async with self.lock:
                await self.hass.async_add_executor_job(self.client.close)
