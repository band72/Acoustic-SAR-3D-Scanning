"""Settings, with their units and limits. The command line, the config file and the web form all use this one list."""

from __future__ import annotations

import dataclasses
import math
import tomllib
from collections.abc import Mapping
from pathlib import Path
from typing import Any


class ConfigError(ValueError):
    """A setting is unknown, missing or out of range."""


def _setting(default: float, group: str, label: str, unit: str, low: float, high: float) -> Any:
    meta = {"group": group, "label": label, "unit": unit, "low": low, "high": high}
    return dataclasses.field(default=default, metadata=meta)


@dataclasses.dataclass(frozen=True, slots=True)
class Config:
    """Everything the solver can be told about the rig. Errors are typical errors (one standard deviation)."""

    # Where the sensors sit, measured forward from the vehicle origin
    radar_ahead_cm: float = _setting(250, "Mounting", "Radar ahead of the vehicle origin", "cm", -2000, 2000)
    camera_ahead_cm: float = _setting(150, "Mounting", "Camera ahead of the vehicle origin", "cm", -2000, 2000)

    # How good each sensor is
    camera_deg: float = _setting(0.1, "Sensor errors", "Camera direction error", "°", 0.005, 5)
    rtk_cm: float = _setting(1.4, "Sensor errors", "RTK position error", "cm", 0.1, 500)
    rtk_deg: float = _setting(0.15, "Sensor errors", "RTK heading error", "°", 0.01, 20)
    speed_ms: float = _setting(0.02, "Sensor errors", "Doppler speed error", "m/s", 0.001, 5)
    turn_degs: float = _setting(0.5, "Sensor errors", "Gyroscope turn-rate error", "°/s", 0.001, 20)
    slip_ms: float = _setting(0.05, "Sensor errors", "Sideways slip", "m/s", 0.001, 5)
    radar_range_cm: float = _setting(150, "Sensor errors", "Radar distance to a camera feature", "cm", 1, 2000)
    rtk_clock_s: float = _setting(0.1, "Sensor errors", "Largest likely RTK clock error", "s", 0.0001, 1)
    camera_clock_s: float = _setting(0.05, "Sensor errors", "Largest likely camera clock error", "s", 0.0001, 1)

    # Speed from Doppler
    vote_tol_ms: float = _setting(0.25, "Speed vote", "Points agree within", "m/s", 0.01, 5)
    vote_min: int = _setting(8, "Speed vote", "Points that must agree", "", 3, 500)
    max_accel_ms2: float = _setting(8, "Speed vote", "Hardest braking", "m/s²", 0.5, 50)
    speed_jump_ms: float = _setting(0.5, "Speed vote", "Replace speeds that jump by more than", "m/s", 0.05, 20)

    # When and how much to solve
    solve_every: int = _setting(10, "Solving", "Scans between live solves", "", 1, 1000)
    live_rounds: int = _setting(2, "Solving", "Rounds in a live solve", "", 1, 5)
    track_scans: int = _setting(20, "Solving", "Longest camera track piece", "scans", 6, 60)
    window_scans: int = _setting(1200, "Solving", "Scans used in a live solve", "", 100, 100000)

    # Lost scans
    max_gap_scans: int = _setting(5, "Lost scans", "Longest gap to bridge", "scans", 0, 50)

    def __post_init__(self) -> None:
        for f in dataclasses.fields(self):
            value, low, high = getattr(self, f.name), f.metadata["low"], f.metadata["high"]
            whole = isinstance(f.default, int) and f.type == "int"
            if isinstance(value, bool) or not isinstance(value, int if whole else (int, float)):
                raise ConfigError(f"{f.name} must be a {'whole ' if whole else ''}number, not {value!r}")
            if not math.isfinite(value) or not low <= value <= high:
                raise ConfigError(f"{f.name} must be between {low} and {high}, not {value}")

    # The solver works in metres
    @property
    def radar_ahead_m(self) -> float:
        return self.radar_ahead_cm / 100

    @property
    def camera_ahead_m(self) -> float:
        return self.camera_ahead_cm / 100

    @property
    def rtk_m(self) -> float:
        return self.rtk_cm / 100

    @property
    def radar_range_m(self) -> float:
        return self.radar_range_cm / 100

    @classmethod
    def from_mapping(cls, values: Mapping[str, Any]) -> Config:
        known = {f.name for f in dataclasses.fields(cls)}
        if unknown := sorted(set(values) - known):
            raise ConfigError(f"Unknown setting: {', '.join(unknown)}")
        return cls(**values)

    @classmethod
    def load(cls, path: Path | None) -> Config:
        if path is None:
            return cls()
        try:
            return cls.from_mapping(tomllib.loads(path.read_text(encoding="utf-8")))
        except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as e:
            raise ConfigError(f"Cannot read settings from {path}: {e}") from e

    def describe(self) -> list[dict[str, Any]]:
        """Each setting with its value, unit and limits, for the web form."""
        return [
            {
                "name": f.name,
                "value": getattr(self, f.name),
                "default": f.default,
                "whole": f.type == "int",
                **f.metadata,
            }
            for f in dataclasses.fields(self)
        ]

    def to_toml(self) -> str:
        out, group = [], ""
        for f in dataclasses.fields(self):
            m = f.metadata
            if m["group"] != group:
                group = m["group"]
                out.append(f"\n# {group}")
            unit = f" ({m['unit']})" if m["unit"] else ""
            out.append(f"{f.name} = {getattr(self, f.name)}  # {m['label']}{unit}")
        return "\n".join(out).lstrip() + "\n"
