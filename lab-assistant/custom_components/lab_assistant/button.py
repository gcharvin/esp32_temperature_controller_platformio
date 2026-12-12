"""PID commands confirmed by the instrument."""

from homeassistant.components.button import ButtonEntity
from homeassistant.const import EntityCategory
from homeassistant.helpers.update_coordinator import CoordinatorEntity

from .coordinator import InstrumentCoordinator


async def async_setup_entry(hass, entry, async_add_entities) -> None:
    coordinator = entry.runtime_data
    if coordinator.pid_supported:
        async_add_entities([
            PidButton(coordinator, "start", "Start PID", "mdi:play"),
            PidButton(coordinator, "stop", "Stop PID", "mdi:stop"),
        ])


class PidButton(CoordinatorEntity[InstrumentCoordinator], ButtonEntity):
    _attr_has_entity_name = True
    _attr_entity_category = EntityCategory.CONFIG
    _attr_extra_state_attributes = {"lab_settings_group": "Operation"}

    def __init__(self, coordinator, operation, label, icon) -> None:
        super().__init__(coordinator)
        self.operation = operation
        self._attr_name = label
        self._attr_icon = icon
        self._attr_device_info = coordinator.device_info
        self._attr_unique_id = f"{coordinator.device_id}:pid_{operation}"

    async def async_press(self) -> None:
        await self.coordinator.async_pid_command(self.operation)
