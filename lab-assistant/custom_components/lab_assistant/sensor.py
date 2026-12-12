"""Expose the instrument's confirmed telemetry."""

from homeassistant.components.sensor import (
    SensorDeviceClass, SensorEntity, SensorEntityDescription, SensorStateClass,
)
from homeassistant.const import EntityCategory, PERCENTAGE, UnitOfElectricPotential, UnitOfTemperature
from homeassistant.core import HomeAssistant
from homeassistant.helpers.entity_platform import AddEntitiesCallback
from homeassistant.helpers.update_coordinator import CoordinatorEntity

from . import LabAssistantEntry
from .coordinator import InstrumentCoordinator
from .entity import SettingEntity

NETWORK_KEYS = {"wifi_ip", "wifi_mac", "ap_ip", "ap_mac", "network_notice"}

SENSORS = (
    SensorEntityDescription(
        key="temperature_c", name="Temperature", device_class=SensorDeviceClass.TEMPERATURE,
        native_unit_of_measurement=UnitOfTemperature.CELSIUS, state_class=SensorStateClass.MEASUREMENT,
    ),
    SensorEntityDescription(
        key="setpoint_c", name="Active setpoint", device_class=SensorDeviceClass.TEMPERATURE,
        native_unit_of_measurement=UnitOfTemperature.CELSIUS,
    ),
    SensorEntityDescription(
        key="output_percent", name="Requested heat output", native_unit_of_measurement=PERCENTAGE,
        state_class=SensorStateClass.MEASUREMENT,
    ),
    SensorEntityDescription(
        key="ambient_c", name="Ambient temperature", device_class=SensorDeviceClass.TEMPERATURE,
        native_unit_of_measurement=UnitOfTemperature.CELSIUS, state_class=SensorStateClass.MEASUREMENT,
    ),
    SensorEntityDescription(
        key="ntc_mv", name="NTC voltage", device_class=SensorDeviceClass.VOLTAGE,
        native_unit_of_measurement=UnitOfElectricPotential.MILLIVOLT, state_class=SensorStateClass.MEASUREMENT,
    ),
    *(SensorEntityDescription(key=key, name=name, entity_category=EntityCategory.DIAGNOSTIC)
      for key, name in (
          ("message", "Controller status"), ("running", "PID status"), ("program_running", "Program status"),
          ("trial_phase", "PID trial phase"), ("control_storage_fault", "Controller storage"),
          ("wifi_ip", "Wi-Fi IP address"), ("wifi_mac", "Wi-Fi MAC address"),
          ("ap_ip", "Access point IP address"), ("ap_mac", "Access point MAC address"),
          ("network_notice", "Network status"),
      )),
)


async def async_setup_entry(hass: HomeAssistant, entry: LabAssistantEntry, async_add_entities: AddEntitiesCallback) -> None:
    coordinator = entry.runtime_data
    async_add_entities(
        InstrumentSensor(coordinator, description)
        for description in SENSORS
        if description.key in coordinator.data.values
    )
    async_add_entities(
        SettingStatus(coordinator, spec)
        for spec in coordinator.settings if spec.kind in ("readonly", "secret")
    )


class InstrumentSensor(CoordinatorEntity[InstrumentCoordinator], SensorEntity):
    _attr_has_entity_name = True

    def __init__(self, coordinator: InstrumentCoordinator, description: SensorEntityDescription) -> None:
        super().__init__(coordinator)
        self.entity_description = description
        self._attr_device_info = coordinator.device_info
        self._attr_unique_id = f"{coordinator.device_id}:{description.key}"

    @property
    def extra_state_attributes(self):
        key = self.entity_description.key
        if key == "temperature_c":
            age = self.coordinator.data.sample_age_s
            return {
                "usb_wifi_configuration": self.coordinator.wifi_supported,
                "sample_age_at_receipt": round(age, 2) if age is not None else None,
            }
        if key in NETWORK_KEYS:
            return {"lab_settings_group": "Network"}
        return None

    @property
    def native_value(self):
        key = self.entity_description.key
        state = self.coordinator.data
        if key == "temperature_c" and not state.measurement_valid:
            return None
        value = state.values.get(key)
        if key in ("running", "program_running") and type(value) is bool:
            return "Running" if value else "Stopped"
        if key == "control_storage_fault" and type(value) is bool:
            return "Fault" if value else "Ready"
        return value if type(value) in (int, float) or isinstance(value, str) and value else None


class SettingStatus(SettingEntity, SensorEntity):
    _attr_entity_category = EntityCategory.DIAGNOSTIC

    def __init__(self, coordinator, spec) -> None:
        super().__init__(coordinator, spec)
        self._attr_native_unit_of_measurement = spec.unit or None

    @property
    def native_value(self):
        if self.spec.kind == "secret":
            configured = self.coordinator.data.settings.get(f"{self.spec.key}_set")
            return {True: "Configured", False: "Not configured"}.get(configured)
        return self.saved
