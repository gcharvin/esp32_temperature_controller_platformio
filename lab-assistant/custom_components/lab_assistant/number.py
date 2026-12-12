"""Numerical instrument configuration."""

from homeassistant.components.number import NumberDeviceClass, NumberEntity, NumberMode

from .entity import SettingEntity


async def async_setup_entry(hass, entry, async_add_entities) -> None:
    coordinator = entry.runtime_data
    async_add_entities(
        InstrumentNumber(coordinator, spec)
        for spec in coordinator.settings if spec.kind in ("number", "int")
    )


class InstrumentNumber(SettingEntity, NumberEntity):
    _attr_mode = NumberMode.BOX

    def __init__(self, coordinator, spec) -> None:
        super().__init__(coordinator, spec)
        self._attr_native_min_value = float(spec.limits[0])
        self._attr_native_step = 1 if spec.kind == "int" else 10 ** -spec.decimals
        self._attr_native_unit_of_measurement = spec.unit or None
        if spec.unit == "°C":
            self._attr_device_class = NumberDeviceClass.TEMPERATURE

    @property
    def native_max_value(self) -> float:
        maximum = self.spec.limits[1]
        if self.spec.key == "setpoint":
            limit = self.coordinator.data.settings.get("max_temperature")
            if type(limit) in (int, float):
                maximum = min(maximum, limit - 1)
        return float(maximum)

    @property
    def native_value(self) -> float | None:
        return float(self.saved) if type(self.saved) in (int, float) else None

    async def async_set_native_value(self, value: float) -> None:
        await self.coordinator.async_set_setting(self.spec.key, value)
