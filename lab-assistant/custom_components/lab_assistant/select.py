"""Instrument configuration with fixed choices."""

from homeassistant.components.select import SelectEntity

from .entity import SettingEntity


async def async_setup_entry(hass, entry, async_add_entities) -> None:
    coordinator = entry.runtime_data
    async_add_entities(InstrumentSelect(coordinator, spec) for spec in coordinator.settings if spec.choices)


class InstrumentSelect(SettingEntity, SelectEntity):
    def __init__(self, coordinator, spec) -> None:
        super().__init__(coordinator, spec)
        self._attr_options = list(spec.choices)

    @property
    def current_option(self) -> str | None:
        return str(self.saved) if self.saved is not None else None

    async def async_select_option(self, option: str) -> None:
        await self.coordinator.async_set_setting(self.spec.key, option)
