"""Non-secret access point and Wi-Fi network names."""

from homeassistant.components.text import TextEntity

from .entity import SettingEntity


async def async_setup_entry(hass, entry, async_add_entities) -> None:
    coordinator = entry.runtime_data
    async_add_entities(InstrumentText(coordinator, spec) for spec in coordinator.settings if spec.kind == "text")


class InstrumentText(SettingEntity, TextEntity):
    _attr_native_min = 0
    _attr_native_max = 32

    @property
    def native_value(self) -> str | None:
        return self.saved if isinstance(self.saved, str) else None

    async def async_set_value(self, value: str) -> None:
        await self.coordinator.async_set_setting(self.spec.key, value)
