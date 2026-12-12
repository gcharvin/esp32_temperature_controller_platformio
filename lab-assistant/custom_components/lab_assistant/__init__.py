"""Home Assistant integration for Lab Assistant instruments."""

from homeassistant.components import websocket_api
from homeassistant.config_entries import ConfigEntry
from homeassistant.const import Platform
from homeassistant.core import HomeAssistant

from .builder import DeviceBuilderView
from .coordinator import InstrumentCoordinator
from .ota import BenchFirmwareView
from .serial_relay import available_serial_ports
from .wifi import InstrumentWifiView

type LabAssistantEntry = ConfigEntry[InstrumentCoordinator]

PLATFORMS = (Platform.SENSOR, Platform.NUMBER, Platform.SWITCH, Platform.SELECT, Platform.TEXT, Platform.BUTTON)


async def async_setup(hass: HomeAssistant, config: dict) -> bool:
    websocket_api.async_register_command(hass, async_serial_ports)
    hass.http.register_view(InstrumentWifiView(hass))
    hass.http.register_view(DeviceBuilderView())
    hass.http.register_view(BenchFirmwareView(hass))
    return True


@websocket_api.require_admin
@websocket_api.websocket_command({"type": "lab_assistant/serial_ports"})
@websocket_api.async_response
async def async_serial_ports(hass, connection, msg) -> None:
    ports = await hass.async_add_executor_job(available_serial_ports)
    connection.send_result(msg["id"], ports)


async def async_setup_entry(hass: HomeAssistant, entry: LabAssistantEntry) -> bool:
    coordinator = InstrumentCoordinator(hass, entry)
    try:
        await coordinator.async_config_entry_first_refresh()
        entry.runtime_data = coordinator
        await hass.config_entries.async_forward_entry_setups(entry, PLATFORMS)
    except BaseException:
        await coordinator.async_close()
        raise
    return True


async def async_unload_entry(hass: HomeAssistant, entry: LabAssistantEntry) -> bool:
    unloaded = await hass.config_entries.async_unload_platforms(entry, PLATFORMS)
    if unloaded:
        await entry.runtime_data.async_close()
    return unloaded
