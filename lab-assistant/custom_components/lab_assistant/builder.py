"""Expose the bundled Device Builder launch settings to Lab Assistant admins."""

import os

from aiohttp.web import Request, Response
from homeassistant.components.http import HomeAssistantView, KEY_HASS_USER


class DeviceBuilderView(HomeAssistantView):
    url = "/api/lab_assistant/device_builder"
    name = "api:lab_assistant:device_builder"

    async def get(self, request: Request) -> Response:
        if not request[KEY_HASS_USER].is_admin:
            return self.json_message("Administrator access is required.", 403)
        return self.json({
            "port": os.environ.get("LAB_ASSISTANT_ESPHOME_PORT", "6052"),
            "url": os.environ.get("LAB_ASSISTANT_ESPHOME_URL", ""),
        })
