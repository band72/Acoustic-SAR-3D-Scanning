"""The sensor settings file (TOML): one table per sensor. Every value has a default, a meaning and limits."""

from __future__ import annotations

import dataclasses
import math
import tomllib
from collections.abc import Mapping
from pathlib import Path
from typing import Any, cast

from rig_fusion.config import ConfigError


def _set(default: Any, about: str, low: float = -math.inf, high: float = math.inf) -> Any:
    meta = {"about": about, "low": low, "high": high}
    if isinstance(default, list):
        return dataclasses.field(default_factory=lambda: list(default), metadata=meta)
    return dataclasses.field(default=default, metadata=meta)


class _Table:
    def __post_init__(self) -> None:
        for f in dataclasses.fields(cast(Any, self)):
            value, name = getattr(self, f.name), f"{type(self).__name__.lower()}.{f.name}"
            wanted = f.default if f.default_factory is dataclasses.MISSING else f.default_factory()
            if isinstance(wanted, (bool, str)):
                if not isinstance(value, type(wanted)):
                    raise ConfigError(f"{name} must be {'true or false' if isinstance(wanted, bool) else 'a text'}")
                continue
            whole = isinstance(wanted, int) or (isinstance(wanted, list) and isinstance(wanted[0], int))
            if isinstance(wanted, list) and (not isinstance(value, list) or len(value) != len(wanted)):
                raise ConfigError(f"{name} must be a list of {len(wanted)} numbers")
            for x in value if isinstance(wanted, list) else [value]:
                if isinstance(x, bool) or not isinstance(x, int if whole else (int, float)) or not math.isfinite(x):
                    raise ConfigError(f"{name} must hold {'whole numbers' if whole else 'numbers'}, not {x!r}")
                if not f.metadata["low"] <= x <= f.metadata["high"]:
                    raise ConfigError(f"{name} must be from {f.metadata['low']} to {f.metadata['high']}, not {x}")


@dataclasses.dataclass(frozen=True, slots=True)
class Clock(_Table):
    port: str = _set("/dev/ttyACM0", "USB port of the timing board")
    rate_hz: int = _set(10, "Radar scans and pictures per second. Must match the timing board", 1, 30)


@dataclasses.dataclass(frozen=True, slots=True)
class Rtk(_Table):
    enabled: bool = _set(True, "Use this sensor")
    port: str = _set("/dev/ttyTHS1", "Serial port of the receiver")
    baud: int = _set(921600, "Speed of that port", 9600, 4_000_000)
    antenna_ahead_cm: float = _set(0.0, "Main antenna ahead of the vehicle origin, cm", -2000, 2000)
    antenna_left_cm: float = _set(0.0, "Main antenna to the left of the vehicle origin, cm", -2000, 2000)
    antenna_up_cm: float = _set(0.0, "Main antenna above the road, cm. Corrects for slopes; 0 = no correction", 0, 1000)
    heading_offset_deg: float = _set(0.0, "Receiver's heading minus the vehicle's heading, degrees", -360, 360)
    origin: list[float] = _set([0.0, 0.0, 0.0], "Map origin: latitude, longitude, height in m. All 0 = first fix")


@dataclasses.dataclass(frozen=True, slots=True)
class Imu(_Table):
    enabled: bool = _set(True, "Use this sensor. The path cannot be solved without a turn rate")
    bus: int = _set(0, "SPI bus: the 0 in /dev/spidev0.1", 0, 99)
    chip: int = _set(0, "SPI chip select: the 1 in /dev/spidev0.1", 0, 9)
    rate_hz: int = _set(200, "Readings per second", 50, 1000)
    up: list[float] = _set([0.0, 0.0, 1.0], "Which way is up, along the chip's own x, y and z axes", -1, 1)


@dataclasses.dataclass(frozen=True, slots=True)
class Radar(_Table):
    enabled: bool = _set(True, "Use this sensor")
    computer_ip: str = _set("192.168.33.30", "Address of this computer on the radar's cable")
    card_ip: str = _set("192.168.33.180", "Address of the DCA1000 capture card")
    packet_delay_us: int = _set(25, "Pause between packets, microseconds", 5, 500)
    # The chirp profile. It must match simulations/awr2243_path_tracking.lua
    start_ghz: float = _set(77.0, "Start frequency, GHz", 76, 81)
    slope_mhz_us: float = _set(25.0, "Slope, MHz per microsecond", 1, 300)
    idle_us: float = _set(7.0, "Idle time, microseconds", 1, 1000)
    adc_start_us: float = _set(4.0, "Sampling starts after, microseconds", 0, 100)
    ramp_end_us: float = _set(33.0, "Ramp length, microseconds", 1, 1000)
    samples: int = _set(256, "Samples per chirp", 64, 1024)
    sample_ksps: int = _set(10000, "Samples per second, in thousands", 1000, 45000)
    loops: int = _set(128, "Loops per scan. Each loop is one chirp from TX1 and one from TX3", 16, 255)
    # What to make of the echoes
    threshold_db: float = _set(14.0, "An echo must stand out from the noise by, dB", 5, 60)
    most_points: int = _set(250, "Keep at most this many points per scan, the strongest", 10, 5000)
    near_cm: float = _set(100.0, "Ignore echoes closer than, cm", 0, 5000)
    range_offset_cm: float = _set(0.0, "Constant to subtract from every distance, cm", -500, 500)
    turned_left_deg: float = _set(0.0, "The radar points this far left of straight ahead, degrees", -180, 180)
    speed_scale: float = _set(1.0, "Multiply every speed by this", 0.9, 1.1)
    mirrored: bool = _set(False, "Swap left and right")
    iq_swapped: bool = _set(False, "Swap I and Q. Needed if near echoes show up far away")


@dataclasses.dataclass(frozen=True, slots=True)
class Camera(_Table):
    enabled: bool = _set(True, "Use this sensor")
    device: str = _set("/dev/video0", "The camera's device")
    fourcc: str = _set("", "Pixel format such as GREY or MJPG. Empty = the camera's own choice")
    size: list[int] = _set([1280, 800], "Picture width and height, pixels", 64, 8192)
    focal: list[float] = _set([800.0, 800.0], "Focal length across and down, pixels. From: rig-sensors lens", 10, 1e5)
    center: list[float] = _set([640.0, 400.0], "Picture center, pixels. From: rig-sensors lens", 0, 8192)
    distortion: list[float] = _set([0.0] * 5, "k1, k2, p1, p2, k3. From: rig-sensors lens", -100, 100)
    turned_left_deg: float = _set(0.0, "The camera points this far left of straight ahead, degrees", -180, 180)
    tilted_down_deg: float = _set(0.0, "The camera points this far below the horizon, degrees", -89, 89)
    rolled_right_deg: float = _set(0.0, "The camera leans this far to the right, degrees", -180, 180)
    ignore_bottom_percent: int = _set(0, "Part of the picture that shows the vehicle itself, percent", 0, 90)
    most_features: int = _set(80, "Features to follow at once", 10, 500)


@dataclasses.dataclass(frozen=True, slots=True)
class Settings:
    clock: Clock = dataclasses.field(default_factory=Clock)
    rtk: Rtk = dataclasses.field(default_factory=Rtk)
    imu: Imu = dataclasses.field(default_factory=Imu)
    radar: Radar = dataclasses.field(default_factory=Radar)
    camera: Camera = dataclasses.field(default_factory=Camera)

    @property
    def dt(self) -> float:
        return 1 / self.clock.rate_hz

    @property
    def sensors(self) -> list[str]:
        """The clock and every sensor in use."""
        return ["clock", *(n for n in ("rtk", "imu", "radar", "camera") if getattr(self, n).enabled)]

    @classmethod
    def from_mapping(cls, values: Mapping[str, Any]) -> Settings:
        kinds = {"clock": Clock, "rtk": Rtk, "imu": Imu, "radar": Radar, "camera": Camera}
        if unknown := sorted(set(values) - set(kinds)):
            raise ConfigError(f"Unknown sensor table: {', '.join(unknown)}")
        made: dict[str, Any] = {}
        for name, kind in kinds.items():
            table = values.get(name, {})
            if not isinstance(table, dict):
                raise ConfigError(f"[{name}] must be a table")
            if unknown := sorted(set(table) - {f.name for f in dataclasses.fields(kind)}):
                raise ConfigError(f"Unknown setting in [{name}]: {', '.join(unknown)}")
            made[name] = kind(**table)
        got = cls(**made)
        if math.hypot(*got.imu.up) < 0.5:
            raise ConfigError("imu.up must point somewhere, such as [0, 0, 1]")
        return got

    @classmethod
    def load(cls, path: Path | None) -> Settings:
        if path is None:
            return cls()
        try:
            return cls.from_mapping(tomllib.loads(path.read_text(encoding="utf-8")))
        except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as e:
            raise ConfigError(f"Cannot read settings from {path}: {e}") from e

    def to_toml(self) -> str:
        out = [
            "# Settings for rig-sensors. Positions are measured from the vehicle origin, the point the path describes."
        ]
        for table in dataclasses.fields(self):
            out.append(f"\n[{table.name}]")
            for f in dataclasses.fields(getattr(self, table.name)):
                value = getattr(getattr(self, table.name), f.name)
                if isinstance(value, bool):
                    text = str(value).lower()
                elif isinstance(value, str):
                    text = '"' + value.replace("\\", "\\\\").replace('"', '\\"') + '"'
                else:
                    text = str(value)
                out.append(f"{f.name} = {text}  # {f.metadata['about']}")
        return "\n".join(out) + "\n"
