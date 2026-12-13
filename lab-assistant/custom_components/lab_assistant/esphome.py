"""Use the temperature and setpoint paired through Home Assistant ESPHome."""

from asyncio import Event, wait_for
from math import isclose, isfinite

from homeassistant.const import ATTR_DEVICE_CLASS, ATTR_UNIT_OF_MEASUREMENT, UnitOfTemperature
from homeassistant.core import HomeAssistant, State, callback
from homeassistant.helpers import entity_registry as er
from homeassistant.helpers.event import async_track_state_change_event
from homeassistant.util.unit_conversion import TemperatureConverter
from lab_instruments import DeviceError, Snapshot


def registry_entry(hass: HomeAssistant, entity: str) -> er.RegistryEntry:
    entry = er.async_get(hass).async_get(entity)
    if entry is None or entry.platform != "esphome" or not entry.entity_id.startswith("sensor."):
        raise DeviceError("Select an ESPHome temperature sensor")
    return entry


def _setpoint_entry(hass: HomeAssistant, sensor: er.RegistryEntry) -> er.RegistryEntry | None:
    if not sensor.device_id:
        return None
    candidates = [
        entry for entry in er.async_entries_for_device(er.async_get(hass), sensor.device_id)
        if entry.platform == "esphome" and entry.domain == "number"
        and entry.config_entry_id == sensor.config_entry_id
        and not entry.disabled and entry.original_name == "Temperature setpoint"
    ]
    return candidates[0] if len(candidates) == 1 else None


def _celsius(state: State | None) -> float | None:
    if state is None or state.attributes.get(ATTR_DEVICE_CLASS) != "temperature":
        return None
    try:
        value = TemperatureConverter.convert(
            float(state.state), state.attributes[ATTR_UNIT_OF_MEASUREMENT], UnitOfTemperature.CELSIUS
        )
    except (ValueError, TypeError, KeyError):
        return None
    return value if isfinite(value) else None


def temperature_sample(hass: HomeAssistant, entity: str) -> Snapshot:
    entry = registry_entry(hass, entity)
    temperature = _celsius(hass.states.get(entry.entity_id))
    if temperature is None:
        raise DeviceError("The ESPHome sensor has no usable temperature reading")
    values = {"temperature_c": temperature}
    settings = {}
    if setpoint := _setpoint_entry(hass, entry):
        settings["setpoint"] = values["setpoint_c"] = _celsius(hass.states.get(setpoint.entity_id))
    return Snapshot(values, settings=settings, measurement_valid=True)


async def set_temperature(hass: HomeAssistant, entity: str, celsius: float) -> Snapshot:
    entry = _setpoint_entry(hass, registry_entry(hass, entity))
    state = hass.states.get(entry.entity_id) if entry else None
    if state is None or _celsius(state) is None or not isfinite(celsius):
        raise DeviceError("The ESPHome setpoint is unavailable")
    confirmed = Event()

    @callback
    def check_confirmation(_event=None) -> None:
        actual = _celsius(hass.states.get(state.entity_id))
        if actual is not None and isclose(actual, celsius, abs_tol=0.05):
            confirmed.set()

    unsubscribe = async_track_state_change_event(hass, [state.entity_id], check_confirmation)
    try:
        check_confirmation()
        if not confirmed.is_set():
            native = TemperatureConverter.convert(
                celsius, UnitOfTemperature.CELSIUS, state.attributes[ATTR_UNIT_OF_MEASUREMENT]
            )
            await hass.services.async_call(
                "number", "set_value", {"entity_id": state.entity_id, "value": native}, blocking=True
            )
            await wait_for(confirmed.wait(), timeout=4)
    except TimeoutError as exc:
        raise DeviceError("The controller did not confirm the requested Wi-Fi setpoint") from exc
    finally:
        unsubscribe()
    return temperature_sample(hass, entity)
