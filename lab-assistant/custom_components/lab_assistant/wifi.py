"""Provision a serial instrument without storing credentials in Home Assistant."""

from aiohttp.web import Request, Response
from homeassistant.components.http import HomeAssistantView, KEY_HASS_USER
from homeassistant.core import HomeAssistant
from homeassistant.exceptions import HomeAssistantError
from lab_instruments import DeviceError
from lab_instruments.usb import WIFI_OPERATIONS

from .const import DOMAIN


class InstrumentWifiView(HomeAssistantView):
    url = "/api/lab_assistant/instruments/{entry_id}/wifi"
    name = "api:lab_assistant:instrument_wifi"

    def __init__(self, hass: HomeAssistant) -> None:
        self.hass = hass

    def _instrument(self, request: Request, entry_id: str):
        if not request[KEY_HASS_USER].is_admin:
            return self.json_message("Administrator access is required.", 403)
        entry = self.hass.config_entries.async_get_entry(entry_id)
        if entry is None or entry.domain != DOMAIN:
            return self.json_message("Instrument not found.", 404)
        coordinator = getattr(entry, "runtime_data", None)
        if coordinator is None or not coordinator.wifi_supported or not coordinator.last_update_success:
            return self.json_message("Connect a USB instrument with Wi-Fi configuration support.", 409)
        return coordinator

    async def get(self, request: Request, entry_id: str) -> Response:
        coordinator = self._instrument(request, entry_id)
        if isinstance(coordinator, Response):
            return coordinator
        state = coordinator.data
        return self.json({
            "ssid": state.settings["ssid"],
            "wifi_ip": state.values.get("wifi_ip"),
            "boot_id": state.boot_id,
            "wifi_tools": state.values.get("wifi_tools") is True,
            "ap_password_supported": "ap_password_set" in state.settings,
            "restart_required": state.values.get("network_notice") in ("Restart to apply", "Redémarrer pour appliquer"),
        })

    async def post(self, request: Request, entry_id: str) -> Response:
        coordinator = self._instrument(request, entry_id)
        if isinstance(coordinator, Response):
            return coordinator
        try:
            payload = await request.json()
        except ValueError:
            return self.json_message("Invalid Wi-Fi settings.", 400)
        if not isinstance(payload, dict):
            return self.json_message("Enter a network name and a valid password.", 400)
        try:
            if set(payload) == {"command"} and payload["command"] in WIFI_OPERATIONS:
                return self.json(await coordinator.async_network_command(payload["command"]))
            if set(payload) == {"ap_password"} and isinstance(payload["ap_password"], str):
                await coordinator.async_set_setting("ap_password", payload["ap_password"])
            elif set(payload) == {"ssid", "password"} and all(isinstance(value, str) for value in payload.values()):
                await coordinator.async_save_wifi(payload["ssid"], payload["password"])
            else:
                return self.json_message("Enter a network name and a valid password.", 400)
        except (DeviceError, HomeAssistantError) as error:
            return self.json_message(str(error), 409)
        except OSError:
            return self.json_message("The serial connection was interrupted. Check the settings over USB before restarting.", 409)
        return self.json({
            "restart_required": coordinator.data.values.get("firmware") != "esphome",
        })
