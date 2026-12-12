"""Boolean instrument configuration."""

from homeassistant.components.switch import SwitchEntity

from .entity import SettingEntity


async def async_setup_entry(hass, entry, async_add_entities) -> None:
    coordinator = entry.runtime_data
    async_add_entities(InstrumentSwitch(coordinator, spec) for spec in coordinator.settings if spec.kind == "bool")


class InstrumentSwitch(SettingEntity, SwitchEntity):
    @property
    def is_on(self) -> bool | None:
        return self.saved if isinstance(self.saved, bool) else None

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_set_setting(self.spec.key, True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_set_setting(self.spec.key, False)
