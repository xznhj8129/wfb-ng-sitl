"""Strict reading of YAML mappings: typed required/optional keys, unknown keys are errors."""

from __future__ import annotations

from typing import Any, Mapping

_MISSING = object()


class ConfigError(ValueError):
    pass


class ConfigReader:
    """Reads one YAML mapping. Every key must be consumed; `done()` rejects leftovers."""

    def __init__(self, data: Any, where: str) -> None:
        if not isinstance(data, Mapping):
            raise ConfigError(f"{where}: expected a mapping, got {type(data).__name__}")
        self._data = data
        self._where = where
        self._used: set[str] = set()

    def _get(self, key: str, default: Any) -> Any:
        self._used.add(key)
        if key in self._data:
            return self._data[key]
        if default is _MISSING:
            raise ConfigError(f"{self._where}: missing required key {key!r}")
        return default

    def _typed(self, key: str, default: Any, types: tuple[type, ...], name: str) -> Any:
        value = self._get(key, default)
        if value is None and default is None:
            return None
        # bool is an int subclass in Python; never accept it where a number is meant.
        if isinstance(value, bool) and bool not in types:
            raise ConfigError(f"{self._where}.{key}: expected {name}, got {value!r}")
        if not isinstance(value, types):
            raise ConfigError(f"{self._where}.{key}: expected {name}, got {value!r}")
        return value

    def str(self, key: str, default: Any = _MISSING) -> str:
        return self._typed(key, default, (str,), "a string")

    def int(self, key: str, default: Any = _MISSING) -> int:
        return self._typed(key, default, (int,), "an integer")

    def float(self, key: str, default: Any = _MISSING) -> float:
        value = self._typed(key, default, (int, float), "a number")
        return None if value is None else float(value)

    def bool(self, key: str, default: Any = _MISSING) -> bool:
        return self._typed(key, default, (bool,), "true or false")

    def list(self, key: str, default: Any = _MISSING) -> list[Any]:
        return self._typed(key, default, (list,), "a list")

    def mapping(self, key: str, default: Any = _MISSING) -> Mapping[str, Any]:
        return self._typed(key, default, (dict,), "a mapping")

    def reader(self, key: str) -> "ConfigReader":
        return ConfigReader(self.mapping(key), f"{self._where}.{key}")

    def done(self) -> None:
        unknown = sorted(set(self._data) - self._used)
        if unknown:
            raise ConfigError(f"{self._where}: unknown keys {unknown}")
