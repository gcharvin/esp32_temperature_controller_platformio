"""Common configuration entities backed by the instrument's profile."""

from homeassistant.const import EntityCategory
from homeassistant.helpers.update_coordinator import CoordinatorEntity
from lab_instruments.model import Setting

from .coordinator import InstrumentCoordinator


class SettingEntity(CoordinatorEntity[InstrumentCoordinator]):
    _attr_has_entity_name = True
    _attr_entity_category = EntityCategory.CONFIG

    def __init__(self, coordinator: InstrumentCoordinator, spec: Setting) -> None:
        super().__init__(coordinator)
        self.spec = spec
        self._attr_device_info = coordinator.device_info
        self._attr_name = spec.label
        suffix = "saved_setpoint" if spec.key == "setpoint" else f"setting:{spec.key}"
        self._attr_unique_id = f"{coordinator.device_id}:{suffix}"

    @property
    def extra_state_attributes(self):
        return {"lab_settings_group": self.spec.group}

    @property
    def saved(self):
        return self.coordinator.data.settings.get(self.spec.key)
