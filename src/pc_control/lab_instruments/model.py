from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from threading import RLock
from time import monotonic
from typing import Protocol

Value = float | int | bool | str | None


class DeviceError(RuntimeError):
    """Échec de mesure, de configuration ou de communication."""


class DeviceTimeout(DeviceError):
    """Aucune réponse attendue dans le délai imparti."""


@dataclass(frozen=True)
class Setting:
    key: str
    label: str
    group: str
    kind: str = "number"
    unit: str = ""
    limits: tuple[float, float] | None = None
    decimals: int = 1
    choices: tuple[str, ...] = ()
    stopped_only: bool = False


@dataclass(frozen=True)
class Profile:
    name: str
    settings: tuple[Setting, ...] = ()
    pid_actions: bool = False
    acquisition: bool = False
    kind: str = "generic"


@dataclass(frozen=True)
class Snapshot:
    values: dict[str, Value]
    settings: dict[str, Value] = field(default_factory=dict)
    measurement_valid: bool = False
    boot_id: str | None = None
    sample_uptime_ms: int | None = None
    sample_age_s: float | None = None
    received_at: datetime = field(default_factory=lambda: datetime.now(timezone.utc))
    received_monotonic: float = field(default_factory=monotonic)

    def age(self) -> float | None:
        if self.sample_age_s is None:
            return None
        return self.sample_age_s + monotonic() - self.received_monotonic


class Device(Protocol):
    name: str
    profile: Profile

    def read(self) -> Snapshot: ...
    def write(self, key: str, value: Value) -> None: ...
    def action(self, operation: str, **args: Value) -> None: ...
    def close(self) -> None: ...


class DeviceSession:
    """Sérialise les accès d’un pupitre et d’une acquisition au même appareil."""

    def __init__(self, device: Device):
        self.device = device
        self._lock = RLock()
        self._owner: str | None = None
        self._closed = False

    @property
    def busy(self) -> bool:
        # Snapshot for the UI. Every mutation checks ownership under the lock.
        return self._owner is not None

    def _check(self, owner: str | None = None, *, write: bool = False) -> None:
        if self._closed:
            raise DeviceError("Session fermée")
        if (owner is not None or write) and owner != self._owner:
            raise DeviceError("Le microscope utilise cet instrument")

    def read(self) -> Snapshot:
        with self._lock:
            self._check()
            return self.device.read()

    def write(self, key: str, value: Value) -> Snapshot:
        with self._lock:
            self._check(write=True)
            self.device.write(key, value)
            return self.device.read()

    def action(self, operation: str, *, owner: str | None = None, **args: Value) -> None:
        with self._lock:
            self._check(owner, write=operation != "stop")
            self.device.action(operation, **args)

    def claim(self, owner: str) -> Snapshot:
        with self._lock:
            self._check(write=True)
            if not self.device.profile.acquisition:
                raise DeviceError("Consignes d’acquisition indisponibles pour ce profil")
            state = self.device.read()
            self._owner = owner
            return state

    def release(self, owner: str) -> None:
        with self._lock:
            if owner == self._owner:
                self._owner = None

    def close(self) -> None:
        with self._lock:
            self._check(write=True)
            self._closed = True
            self.device.close()
