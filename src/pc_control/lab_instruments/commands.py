"""Write and verify settings using an instrument's shared profile."""

from math import isclose, isfinite
import re

from .model import DeviceError, DeviceSession, Snapshot, Value


def write_setting(session: DeviceSession, key: str, value: Value) -> Snapshot:
    spec = next((item for item in session.device.profile.settings if item.key == key), None)
    if spec is None or spec.kind == "readonly":
        raise DeviceError("This setting is unavailable on the instrument.")
    if key == "ota_key":
        valid = isinstance(value, str) and (value == "" or re.fullmatch(r"[a-f0-9]{64}", value) is not None)
    elif spec.kind == "bool":
        valid = type(value) is bool
    elif spec.choices:
        valid = str(value) in spec.choices
        if valid and spec.kind == "baud":
            value = int(value)
    elif spec.kind in ("text", "secret"):
        limit = 63 if spec.kind == "secret" else 32
        try:
            length = len(value.encode("utf-8"))
        except (AttributeError, UnicodeEncodeError):
            raise DeviceError("Invalid text for this setting.") from None
        valid = length <= limit and not any(ord(char) < 32 or ord(char) == 127 for char in value)
        if spec.kind == "secret":
            valid &= length >= 8 or value == "" and key == "password"
    else:
        valid = type(value) in (int, float) and isfinite(value)
        if valid and spec.limits:
            valid = spec.limits[0] <= value <= spec.limits[1]
        if valid and spec.kind == "int":
            valid = int(value) == value
            value = int(value)
    if not valid:
        raise DeviceError(f"Invalid value for {spec.label}.")

    if spec.kind == "secret":
        try:
            state = session.write(key, value)
        except (DeviceError, OSError):
            raise DeviceError("The controller did not confirm the password update.") from None
        confirmed = state.settings.get(f"{key}_set") is bool(value)
    else:
        state = session.write(key, value)
        actual = state.settings.get(key)
        if type(value) in (int, float):
            tolerance = 0.005 if key == "setpoint" else 0.00001
            confirmed = type(actual) in (int, float) and isclose(value, actual, abs_tol=tolerance)
        else:
            confirmed = type(actual) is type(value) and actual == value
    if not confirmed:
        raise DeviceError("The controller did not confirm the requested setting.")
    return state
