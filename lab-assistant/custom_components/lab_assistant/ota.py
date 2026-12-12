"""OTA updates for the PlatformIO Bench PID firmware."""

import asyncio
from base64 import b64decode
import hashlib
import hmac
from ipaddress import IPv4Address
import json
import re

from aiohttp import ClientError, ClientTimeout
from aiohttp.web import Request, Response
from homeassistant.components.http import HomeAssistantView, KEY_HASS_USER
from homeassistant.core import HomeAssistant
from homeassistant.exceptions import HomeAssistantError
from homeassistant.helpers.aiohttp_client import async_get_clientsession

from .const import CONF_SOURCE, DOMAIN, SOURCE_SERIAL

PRODUCT = "noirbleu-bench-pid-esp32-v1"
MAX_FIRMWARE_SIZE = 0x140000
ESP32_APP_MAGIC = b"\x32\x54\xcd\xab"
HEX_KEY = re.compile(r"[0-9a-fA-F]{64}")


async def ota_request(session, method, url, timeout, **kwargs):
    async with session.request(method, url, timeout=timeout, allow_redirects=False, **kwargs) as response:
        body = bytearray()
        async for part in response.content.iter_chunked(1024):
            body.extend(part)
            if len(body) > 1024:
                raise HomeAssistantError("Unexpected response from the OTA endpoint.")
        try:
            data = json.loads(body)
        except ValueError:
            raise HomeAssistantError("Unexpected response from the OTA endpoint.") from None
        if not isinstance(data, dict):
            raise HomeAssistantError("Unexpected response from the OTA endpoint.")
        if response.status != 200:
            descriptions = {
                400: "The controller rejected the image or its integrity check failed.",
                401: "The controller rejected the OTA key or the challenge expired.",
                403: "OTA is disabled on this controller.",
                409: "The controller is busy. Finish any acquisition, calibration or update before retrying.",
            }
            raise HomeAssistantError(descriptions.get(response.status, "The controller refused the OTA request."))
        return data


async def upload_firmware(
    hass: HomeAssistant, address: IPv4Address, key: bytes, image: bytes, expected_mac: str | None,
) -> bool:
    session = async_get_clientsession(hass)
    url = f"http://{address}:8208/ota"
    short = ClientTimeout(total=5)
    challenge = await ota_request(session, "GET", url, short)
    nonce = challenge.get("nonce")
    boot = challenge.get("boot_id")
    if (challenge.get("product") != PRODUCT or not isinstance(nonce, str)
            or not re.fullmatch(r"[a-f0-9]{32}", nonce) or not isinstance(boot, str)):
        raise HomeAssistantError("The selected address did not identify itself as a Bench PID controller.")
    if expected_mac and challenge.get("mac") != expected_mac:
        raise HomeAssistantError("The selected IP belongs to a different Bench PID controller.")
    digest = hashlib.sha256(image).hexdigest()
    message = f"{PRODUCT}:{nonce}:{len(image)}:{digest}".encode("ascii")
    headers = {
        "Content-Type": "application/octet-stream",
        "X-Bench-Nonce": nonce,
        "X-Bench-SHA256": digest,
        "X-Bench-Auth": hmac.new(key, message, hashlib.sha256).hexdigest(),
    }
    accepted = await ota_request(session, "POST", url, ClientTimeout(total=100, connect=5), data=image, headers=headers)
    if accepted.get("status") != "accepted":
        raise HomeAssistantError("The controller did not confirm the firmware update.")

    for _ in range(12):
        await asyncio.sleep(2)
        try:
            current = await ota_request(session, "GET", url, ClientTimeout(total=2))
        except (ClientError, TimeoutError, HomeAssistantError):
            continue
        current_boot = current.get("boot_id")
        if (current.get("product") == PRODUCT and isinstance(current_boot, str) and current_boot != boot
                and (not expected_mac or current.get("mac") == expected_mac)):
            return True
    return False


class BenchFirmwareView(HomeAssistantView):
    url = "/api/lab_assistant/instruments/{entry_id}/firmware"
    name = "api:lab_assistant:bench_firmware"

    def __init__(self, hass: HomeAssistant) -> None:
        self.hass = hass

    def _entry(self, request: Request, entry_id: str):
        if not request[KEY_HASS_USER].is_admin:
            return self.json_message("Administrator access is required.", 403)
        entry = self.hass.config_entries.async_get_entry(entry_id)
        if entry is None or entry.domain != DOMAIN or entry.data.get(CONF_SOURCE) != SOURCE_SERIAL:
            return self.json_message("A Bench PID instrument entry is required.", 404)
        return entry

    async def get(self, request: Request, entry_id: str) -> Response:
        entry = self._entry(request, entry_id)
        if isinstance(entry, Response):
            return entry
        coordinator = getattr(entry, "runtime_data", None)
        state = getattr(coordinator, "data", None)
        return self.json({
            "ip": state.values.get("wifi_ip", "") if state else "",
            "usb_ota_supported": bool(state and state.values.get("ota_supported") and coordinator.last_update_success),
            "key_configured": bool(state and state.settings.get("ota_key_set")),
        })

    async def post(self, request: Request, entry_id: str) -> Response:
        entry = self._entry(request, entry_id)
        if isinstance(entry, Response):
            return entry
        if request.content_length is None or request.content_length > 4 * ((MAX_FIRMWARE_SIZE + 2) // 3) + 1024:
            return self.json_message("The firmware image exceeds the Bench PID OTA partition size.", 413)
        try:
            payload = await request.json()
        except ValueError:
            return self.json_message("Invalid OTA request.", 400)
        if not isinstance(payload, dict):
            return self.json_message("Invalid OTA request.", 400)

        key = payload.get("key")
        if not isinstance(key, str) or not HEX_KEY.fullmatch(key):
            return self.json_message("The OTA key must contain 64 hexadecimal characters.", 400)
        if set(payload) == {"key"}:
            coordinator = getattr(entry, "runtime_data", None)
            if coordinator is None or coordinator.data is None or not coordinator.data.values.get("ota_supported"):
                return self.json_message("Install the Bench PID OTA firmware over USB first.", 409)
            try:
                await coordinator.async_set_setting("ota_key", key.lower())
            except HomeAssistantError as error:
                return self.json_message(str(error), 409)
            return self.json({"key_configured": True})

        try:
            address = IPv4Address(payload["ip"])
            if address.is_loopback or address.is_link_local or address.is_multicast or address.is_reserved or address.is_unspecified:
                raise ValueError
            image = b64decode(payload["firmware"], validate=True)
        except (ValueError, KeyError, TypeError):
            return self.json_message("Enter a controller LAN IPv4 address and select the firmware binary.", 400)
        if (len(image) > MAX_FIRMWARE_SIZE or not image.startswith(b"\xe9")
                or image[32:36] != ESP32_APP_MAGIC or PRODUCT.encode() + b"\0" not in image):
            return self.json_message("Select the Bench PID firmware.bin from the PlatformIO build.", 400)
        expected_mac = None
        if entry.unique_id and entry.unique_id.startswith("temperature:"):
            expected_mac = entry.unique_id.removeprefix("temperature:")
        try:
            restarted = await upload_firmware(self.hass, address, bytes.fromhex(key), image, expected_mac)
        except HomeAssistantError as error:
            return self.json_message(str(error), 409)
        except (ClientError, TimeoutError):
            return self.json_message("The OTA connection could not be confirmed. Check the controller IP and status.", 502)
        return self.json({"restart_confirmed": restarted})
