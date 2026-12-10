"""Python/MQTT adapter for the shared native Wasserverteiler C model."""

from __future__ import annotations

import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
from typing import Any


ROOT = Path(__file__).resolve().parent
MODEL_SOURCE = ROOT / "valve_model" / "valve_model.c"
MODEL_HEADER = ROOT / "valve_model" / "valve_model.h"


class _ValveConfig(ctypes.Structure):
    _fields_ = [
        ("travel_time_ms_per_90", ctypes.c_double),
        ("hall_tolerance_degrees", ctypes.c_double),
        ("magnet_positions", ctypes.c_double * 4),
        ("magnet_count", ctypes.c_size_t),
        ("hall_field_high", ctypes.c_bool),
    ]


def _load_model_library() -> ctypes.CDLL:
    configured = os.environ.get("WASSERVERTEILER_MODEL_LIBRARY")
    if configured:
        library_path = Path(configured)
    else:
        digest = hashlib.sha256(
            MODEL_SOURCE.read_bytes() + MODEL_HEADER.read_bytes()
        ).hexdigest()[:16]
        cache = Path(tempfile.gettempdir()) / "zephyr-valve-model"
        cache.mkdir(parents=True, exist_ok=True)
        library_path = cache / f"libvalve_model-{digest}.so"
        if not library_path.is_file():
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c99",
                    "-O2",
                    "-fPIC",
                    "-shared",
                    str(MODEL_SOURCE),
                    "-lm",
                    "-o",
                    str(library_path),
                ],
                check=True,
                capture_output=True,
                text=True,
            )

    lib = ctypes.CDLL(str(library_path))
    lib.wg_valve_normalize_angle.argtypes = [ctypes.c_double]
    lib.wg_valve_normalize_angle.restype = ctypes.c_double
    lib.wg_relay_apply_error.argtypes = [ctypes.c_bool, ctypes.c_int]
    lib.wg_relay_apply_error.restype = ctypes.c_bool
    lib.wg_valve_model_new.argtypes = [ctypes.c_double, ctypes.c_uint64]
    lib.wg_valve_model_new.restype = ctypes.c_void_p
    lib.wg_valve_model_free.argtypes = [ctypes.c_void_p]
    lib.wg_valve_model_configure.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_ValveConfig),
    ]
    lib.wg_valve_model_configure.restype = ctypes.c_int
    lib.wg_valve_model_set_relay_errors.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_int,
    ]
    lib.wg_valve_model_set_angle.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double,
        ctypes.c_uint64,
    ]
    lib.wg_valve_model_update.argtypes = [
        ctypes.c_void_p,
        ctypes.c_bool,
        ctypes.c_bool,
        ctypes.c_bool,
        ctypes.c_uint64,
    ]
    lib.wg_valve_model_angle.argtypes = [ctypes.c_void_p]
    lib.wg_valve_model_angle.restype = ctypes.c_double
    lib.wg_valve_model_hall_level.argtypes = [ctypes.c_void_p]
    lib.wg_valve_model_hall_level.restype = ctypes.c_bool
    lib.wg_valve_model_effective_relay.argtypes = [ctypes.c_void_p, ctypes.c_bool]
    lib.wg_valve_model_effective_relay.restype = ctypes.c_bool
    return lib


_C = _load_model_library()


def load_profile() -> dict[str, Any]:
    path = ROOT / "profiles" / "wasserverteiler.json"
    profile = json.loads(path.read_text(encoding="utf-8"))
    if profile.get("name") != "wasserverteiler":
        raise ValueError(f"invalid Wasserverteiler node profile: {path}")
    return profile


class ValveBehavior:
    """Map dashboard configuration and GPIO bytes onto two shared C models."""

    _ERRORS = {
        "none": 0,
        "normal": 0,
        "stays_open": 1,
        "stay_open": 1,
        "stays_closed": 2,
        "stay_closed": 2,
        "stay_close": 2,
    }

    def __init__(self, profile: dict[str, Any], *, now: float | None = None):
        # Keep caller-owned profile data untouched while applying MQTT deltas.
        self.config = json.loads(json.dumps(profile["node_configuration"]))
        self._last_time = time.monotonic() if now is None else float(now)
        now_us = self._to_us(self._last_time)
        self.error_configuration: dict[str, str] = {}
        self._relay_channels: dict[int, tuple[str, str]] = {}
        self._models: dict[str, int] = {}

        for valve, spec in self.config["valves"].items():
            model = _C.wg_valve_model_new(float(spec["initial_degree"]), now_us)
            if not model:
                raise MemoryError(f"could not create valve model for {valve}")
            self._models[valve] = model
        self._update_relay_channels()
        self._configure_models()

    def close(self) -> None:
        for model in self._models.values():
            _C.wg_valve_model_free(model)
        self._models.clear()

    @staticmethod
    def _to_us(seconds: float) -> int:
        return max(0, round(seconds * 1_000_000))

    @property
    def angles(self) -> dict[str, float]:
        return {
            name: float(_C.wg_valve_model_angle(model))
            for name, model in self._models.items()
        }

    def configure(self, values: dict[str, Any]) -> None:
        """Validate dashboard deltas and synchronize config into the C core."""
        errors = values.get("ERROR-configuration")
        if errors is not None:
            self.set_error_configuration(errors)

        mapping = values.get("relay_mapping")
        if mapping is not None:
            if (
                not isinstance(mapping, list)
                or len(mapping) != 4
                or set(mapping) != {1, 2, 3, 4}
            ):
                raise ValueError("relay_mapping must be a permutation of [1,2,3,4]")
            order = (
                ("home_supply", "open"),
                ("home_supply", "close"),
                ("cistern_supply", "open"),
                ("cistern_supply", "close"),
            )
            for output, (valve, direction) in zip(mapping, order):
                entry = next(
                    spec for spec in self.config["relay_mapping"].values()
                    if spec["valve"] == valve and spec["direction"] == direction
                )
                entry["output_index"] = output - 1
            self._update_relay_channels()

        hall_mapping = values.get("hall_mapping")
        if hall_mapping is not None:
            if (
                not isinstance(hall_mapping, list)
                or len(hall_mapping) != 2
                or set(hall_mapping) != {0, 1}
            ):
                raise ValueError("hall_mapping must assign Hall1 and Hall2 once each")
            for valve, index in zip(("home_supply", "cistern_supply"), hall_mapping):
                self.config["hall_sensors"][f"hall{index + 1}"]["valve"] = valve

        magnets = values.get("magnets_degree")
        if magnets is not None:
            if not isinstance(magnets, dict):
                raise ValueError("magnets_degree must be an object")
            for valve in self._models:
                positions = magnets.get(valve)
                if (
                    not isinstance(positions, list)
                    or not 1 <= len(positions) <= 4
                    or any(
                        not isinstance(position, (int, float))
                        or not math.isfinite(position)
                        or not 0 <= position < 360
                        for position in positions
                    )
                ):
                    raise ValueError(f"invalid magnet positions for {valve}")
                self.config["valves"][valve]["magnet_positions_degree"] = positions

        field_levels = values.get("hall_field_level")
        if field_levels is not None:
            if (
                not isinstance(field_levels, list)
                or len(field_levels) != 2
                or any(level not in ("high", "low") for level in field_levels)
            ):
                raise ValueError("hall_field_level must contain two high/low values")
            hall_mapping = hall_mapping or (0, 1)
            for valve, hall_index in zip(
                ("home_supply", "cistern_supply"), hall_mapping
            ):
                self.config["hall_sensors"][f"hall{hall_index + 1}"]["field_level"] = (
                    field_levels[0 if valve == "home_supply" else 1]
                )

        tolerance = values.get("hall_tolerance_degrees")
        if tolerance is not None:
            if (
                not isinstance(tolerance, (int, float))
                or not math.isfinite(tolerance)
                or not 0 <= tolerance <= 45
            ):
                raise ValueError("Hall tolerance must be between 0 and 45 degrees")
            for spec in self.config["hall_sensors"].values():
                spec["activation_tolerance_degrees"] = float(tolerance)

        travel_time = values.get("travel_time_ms_per_90_degrees")
        if travel_time is not None:
            if (
                not isinstance(travel_time, (int, float))
                or not math.isfinite(travel_time)
                or not 1 <= travel_time <= 300000
            ):
                raise ValueError("travel time must be between 1 and 300000 ms")
            self.config["travel_time_ms_per_90_degrees"] = float(travel_time)

        self._configure_models()

    def _update_relay_channels(self) -> None:
        channels = {
            int(spec["output_index"]): (spec["valve"], spec["direction"])
            for spec in self.config["relay_mapping"].values()
        }
        if len(channels) != 4 or set(channels) != {0, 1, 2, 3}:
            raise ValueError("relay output indexes must be unique and cover 0..3")
        self._relay_channels = channels

    def _configure_models(self) -> None:
        travel = float(self.config["travel_time_ms_per_90_degrees"])
        for valve, model in self._models.items():
            hall_spec = next(
                spec for spec in self.config["hall_sensors"].values()
                if spec["valve"] == valve
            )
            magnets = self.config["valves"][valve]["magnet_positions_degree"]
            config = _ValveConfig()
            config.travel_time_ms_per_90 = travel
            config.hall_tolerance_degrees = float(
                hall_spec["activation_tolerance_degrees"]
            )
            config.magnet_count = len(magnets)
            config.hall_field_high = hall_spec["field_level"].lower() == "high"
            for index, position in enumerate(magnets):
                config.magnet_positions[index] = float(position)
            if _C.wg_valve_model_configure(model, ctypes.byref(config)) != 0:
                raise ValueError(f"invalid behavior configuration for {valve}")

            relay_ids = {
                spec["direction"]: relay
                for relay, spec in self.config["relay_mapping"].items()
                if spec["valve"] == valve
            }
            _C.wg_valve_model_set_relay_errors(
                model,
                self._ERRORS[self.error_configuration.get(relay_ids["open"], "none")],
                self._ERRORS[self.error_configuration.get(relay_ids["close"], "none")],
            )

    def set_angle(self, valve: str, degree: float) -> None:
        if valve not in self._models or not math.isfinite(degree):
            raise ValueError("unknown valve or invalid angle")
        _C.wg_valve_model_set_angle(
            self._models[valve], float(degree), self._to_us(self._last_time)
        )

    @staticmethod
    def normalize_angle(degree: float) -> float:
        if not math.isfinite(degree):
            raise ValueError("valve angle must be finite")
        return float(_C.wg_valve_normalize_angle(float(degree)))

    @staticmethod
    def _normalize_error(defect: Any) -> str:
        aliases = {
            "none": "none",
            "normal": "none",
            "stays_open": "stays_open",
            "stay_open": "stays_open",
            "stuck_open": "stays_open",
            "stays_closed": "stays_closed",
            "stay_closed": "stays_closed",
            "stay_close": "stays_closed",
            "stuck_closed": "stays_closed",
        }
        key = defect.strip().lower().replace(" ", "_").replace("-", "_") \
            if isinstance(defect, str) else ""
        if key not in aliases:
            raise ValueError("relay defect must be Normal, Stay OPEN, or Stay CLOSE")
        return aliases[key]

    def set_error_configuration(self, values: dict[str, Any]) -> None:
        if not isinstance(values, dict):
            raise ValueError("ERROR-configuration must be a JSON object")
        normalized = {}
        for relay, defect in values.items():
            if relay not in self.config["relay_mapping"]:
                raise ValueError(f"unknown relay {relay!r}")
            normalized[relay] = self._normalize_error(defect)
        self.error_configuration = normalized
        self._configure_models()

    def effective_relay_levels(
        self, relay_levels: list[int] | tuple[int, ...]
    ) -> tuple[bool, ...]:
        result = [bool(value) for value in relay_levels]
        for relay, defect in self.error_configuration.items():
            index = int(self.config["relay_mapping"][relay]["output_index"])
            error = self._ERRORS[defect]
            if index < len(result):
                result[index] = bool(
                    _C.wg_relay_apply_error(result[index], error)
                )
        return tuple(result)

    def update(
        self,
        relay_levels: list[int] | tuple[int, ...],
        power_enabled: bool,
        *,
        now: float | None = None,
    ) -> tuple[dict[str, float], dict[str, bool]]:
        current_time = time.monotonic() if now is None else float(now)
        now_us = self._to_us(current_time)
        for valve, model in self._models.items():
            raw: dict[str, bool] = {"open": False, "close": False}
            for channel, (mapped_valve, direction) in self._relay_channels.items():
                if mapped_valve == valve and channel < len(relay_levels):
                    raw[direction] = bool(relay_levels[channel])
            _C.wg_valve_model_update(
                model, raw["open"], raw["close"], bool(power_enabled), now_us
            )
        self._last_time = current_time
        return dict(self.angles), self.hall_levels

    @property
    def hall_levels(self) -> dict[str, bool]:
        levels: dict[str, bool] = {}
        for name, spec in self.config["hall_sensors"].items():
            levels[name] = bool(
                _C.wg_valve_model_hall_level(self._models[spec["valve"]])
            )
        return levels

    @property
    def effective_relay_states(self) -> dict[str, dict[str, bool]]:
        return {
            valve: {
                direction: bool(
                    _C.wg_valve_model_effective_relay(
                        model, direction == "open"
                    )
                )
                for direction in ("open", "close")
            }
            for valve, model in self._models.items()
        }

    def __del__(self):
        self.close()
