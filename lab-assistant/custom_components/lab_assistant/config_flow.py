"""Select a source and verify communication during setup."""

from typing import Any

import voluptuous as vol

from homeassistant.config_entries import ConfigFlow, ConfigFlowResult
from homeassistant.const import CONF_ENTITY_ID, CONF_PORT
from homeassistant.helpers import selector
from lab_instruments import DeviceError
from lab_instruments.temperature import FRAMES, RATES

from .client import InstrumentClient
from .const import CONF_BAUD, CONF_FRAMING, CONF_SOURCE, DOMAIN, SOURCE_ESPHOME, SOURCE_SERIAL, SOURCE_SIMULATOR
from .esphome import registry_entry, temperature_sample
from .serial_relay import available_serial_ports, is_windows_port


class LabAssistantConfigFlow(ConfigFlow, domain=DOMAIN):
    VERSION = 1

    async def async_step_user(self, user_input: dict[str, Any] | None = None) -> ConfigFlowResult:
        return self.async_show_menu(step_id="user", menu_options=[SOURCE_SERIAL, SOURCE_ESPHOME, SOURCE_SIMULATOR])

    async def async_step_simulator(self, user_input: dict[str, Any] | None = None) -> ConfigFlowResult:
        await self.async_set_unique_id(SOURCE_SIMULATOR)
        self._abort_if_unique_id_configured()
        return self.async_create_entry(
            title="Temperature simulator", data={CONF_SOURCE: SOURCE_SIMULATOR}
        )

    async def async_step_esphome(self, user_input: dict[str, Any] | None = None) -> ConfigFlowResult:
        errors: dict[str, str] = {}
        if user_input is not None:
            entity_id = user_input[CONF_ENTITY_ID]
            try:
                temperature_sample(self.hass, entity_id)
                entity = registry_entry(self.hass, entity_id)
            except DeviceError:
                errors["base"] = "no_temperature"
            else:
                state = self.hass.states.get(entity.entity_id)
                title = state.name if state is not None else entity.entity_id
                await self.async_set_unique_id(f"esphome:{entity.id}")
                self._abort_if_unique_id_configured()
                return self.async_create_entry(
                    title=title,
                    data={CONF_SOURCE: SOURCE_ESPHOME, CONF_ENTITY_ID: entity.id},
                )
        schema = vol.Schema({
            vol.Required(CONF_ENTITY_ID): selector.EntitySelector(
                selector.EntitySelectorConfig(filter={"integration": "esphome", "domain": "sensor", "device_class": "temperature"})
            ),
        })
        return self.async_show_form(step_id="esphome", data_schema=schema, errors=errors)

    async def async_step_serial(self, user_input: dict[str, Any] | None = None) -> ConfigFlowResult:
        errors: dict[str, str] = {}
        entry = self._get_reconfigure_entry() if self.source == "reconfigure" else None
        values = user_input if user_input is not None else entry.data if entry else {}
        if user_input is not None:
            port = values[CONF_PORT].strip()
            windows = is_windows_port(port.upper())
            if windows:
                port = port.upper()
            if not (windows or port.startswith("/dev/")):
                errors[CONF_PORT] = "invalid_port"
            else:
                self._async_abort_entries_match({CONF_PORT: port})
                settings = {**values, CONF_SOURCE: SOURCE_SERIAL, CONF_PORT: port}

                def probe():
                    client = InstrumentClient(settings)
                    try:
                        return client.read()
                    finally:
                        client.close()

                try:
                    state = await self.hass.async_add_executor_job(probe)
                except (DeviceError, OSError):
                    errors["base"] = "cannot_connect_windows" if windows else "cannot_connect"
                else:
                    mac = state.values.get("wifi_mac")
                    unique_id = f"temperature:{mac.lower()}" if isinstance(mac, str) and len(mac) == 17 else f"serial:{port}"
                    if entry is not None:
                        if entry.unique_id and entry.unique_id.startswith("temperature:") and entry.unique_id != unique_id:
                            return self.async_abort(reason="unique_id_mismatch")
                        return self.async_update_reload_and_abort(entry, data_updates=settings)
                    await self.async_set_unique_id(unique_id)
                    self._abort_if_unique_id_configured()
                    return self.async_create_entry(title="Temperature controller", data=settings)

        detected = await self.hass.async_add_executor_job(available_serial_ports)
        configured = {
            entry.data[CONF_PORT] for entry in self._async_current_entries()
            if entry.data[CONF_SOURCE] == SOURCE_SERIAL
        }
        options = []
        usb_ports = []
        for device in detected["ports"]:
            port = device["port"]
            label = f"{port} · {device['description']} · {device['host']}"
            if port in configured:
                label += " (already added)"
            options.append(selector.SelectOptionDict(value=port, label=label))
            if device["usb"]:
                usb_ports.append(port)

        candidates = [port for port in usb_ports if port not in configured] or usb_ports
        suggested_port = candidates[0] if len(candidates) == 1 else vol.UNDEFINED
        port_selector = (
            selector.SelectSelector(selector.SelectSelectorConfig(options=options, custom_value=True))
            if options else selector.TextSelector()
        )
        schema = vol.Schema({
            vol.Required(CONF_PORT, default=values.get(CONF_PORT, suggested_port)): port_selector,
            vol.Required(CONF_BAUD, default=values.get(CONF_BAUD, 115200)): vol.In(RATES),
            vol.Required(CONF_FRAMING, default=values.get(CONF_FRAMING, "8N1")): vol.In(FRAMES),
        })
        return self.async_show_form(step_id="serial", data_schema=schema, errors=errors)

    async def async_step_reconfigure(self, user_input: dict[str, Any] | None = None) -> ConfigFlowResult:
        if self._get_reconfigure_entry().data[CONF_SOURCE] != SOURCE_SERIAL:
            return self.async_abort(reason="reconfigure_serial_only")
        return await self.async_step_serial(user_input)
