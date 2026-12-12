"""Use a temperature sensor already paired through Home Assistant ESPHome."""

from math import isfinite

from homeassistant.const import ATTR_DEVICE_CLASS, ATTR_UNIT_OF_MEASUREMENT, UnitOfTemperature
from homeassistant.core import HomeAssistant
from homeassistant.helpers import entity_registry as er
from homeassistant.util.unit_conversion import TemperatureConverter
from lab_instruments import DeviceError, Snapshot


def registry_entry(hass: HomeAssistant, entity: str) -> er.RegistryEntry:
    entry = er.async_get(hass).async_get(entity)
    if entry is None or entry.platform != "esphome" or not entry.entity_id.startswith("sensor."):
        raise DeviceError("Select an ESPHome temperature sensor")
    return entry


def temperature_sample(hass: HomeAssistant, entity: str) -> Snapshot:
    entry = registry_entry(hass, entity)
    state = hass.states.get(entry.entity_id)
    if state is None or state.attributes.get(ATTR_DEVICE_CLASS) != "temperature":
        raise DeviceError("The ESPHome temperature sensor is unavailable")
    try:
        temperature = TemperatureConverter.convert(
            float(state.state), state.attributes[ATTR_UNIT_OF_MEASUREMENT], UnitOfTemperature.CELSIUS
        )
    except (ValueError, TypeError, KeyError) as exc:
        raise DeviceError("The ESPHome sensor has no usable temperature reading") from exc
    if not isfinite(temperature):
        raise DeviceError("The ESPHome sensor has no usable temperature reading")
    return Snapshot({"temperature_c": temperature}, measurement_valid=True)
