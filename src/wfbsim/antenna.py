"""Antenna gain pattern and pointing (CONTRACT.md §3.1)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from .config_reader import ConfigError, ConfigReader
from .geo import LookAngle

# Pattern shape of 3GPP TR 38.901 Table 7.3-1, with the antenna's own peak gain and beamwidths: in each
# plane the attenuation is 12·(off-boresight angle / half-power beamwidth)² dB, i.e. 3 dB at the
# half-power edge, and each plane and their sum are capped at the floor (A_max = SLA_V = 30 dB there).
_MAIN_LOBE_DB = 12.0
DEFAULT_MAX_ATTENUATION_DB = 30.0


@dataclass(frozen=True)
class FixedPointing:
    boresight: LookAngle


@dataclass(frozen=True)
class TrackPointing:
    """An ideal tracker: the boresight is on `target`'s current position (no slew rate, no lag)."""

    target: str     # node name


@dataclass(frozen=True)
class AntennaConfig:
    gain_dbi: float                          # peak (boresight) gain
    horizontal_beamwidth_deg: float | None   # full half-power width; None = omnidirectional in azimuth
    vertical_beamwidth_deg: float | None     # full half-power width; None = no elevation pattern
    max_attenuation_db: float
    pointing: FixedPointing | TrackPointing | None   # None exactly when the antenna has no pattern

    def gain_toward(self, boresight: LookAngle, direction: LookAngle) -> float:
        attenuation = 0.0
        if self.horizontal_beamwidth_deg is not None:
            off = (direction.azimuth_deg - boresight.azimuth_deg + 180.0) % 360.0 - 180.0
            attenuation += min(_MAIN_LOBE_DB * (off / self.horizontal_beamwidth_deg) ** 2, self.max_attenuation_db)
        if self.vertical_beamwidth_deg is not None:
            off = direction.elevation_deg - boresight.elevation_deg
            attenuation += min(_MAIN_LOBE_DB * (off / self.vertical_beamwidth_deg) ** 2, self.max_attenuation_db)
        return self.gain_dbi - min(attenuation, self.max_attenuation_db)

    def describe(self) -> str:
        if self.pointing is None:
            return f"{self.gain_dbi:g} dBi"
        h = f"{self.horizontal_beamwidth_deg:g}°" if self.horizontal_beamwidth_deg is not None else "omni"
        v = f"{self.vertical_beamwidth_deg:g}°" if self.vertical_beamwidth_deg is not None else "-"
        if isinstance(self.pointing, TrackPointing):
            aim = f"tracking {self.pointing.target}"
        elif self.horizontal_beamwidth_deg is None:
            aim = f"el {self.pointing.boresight.elevation_deg:g}°"
        else:
            aim = f"az {self.pointing.boresight.azimuth_deg:g}° el {self.pointing.boresight.elevation_deg:g}°"
        return f"{self.gain_dbi:g} dBi {h} x {v} {aim}"


def antenna_config(data: Mapping[str, Any], where: str) -> AntennaConfig:
    r = ConfigReader(data, where)
    gain = r.float("gain_dbi")
    beam = ConfigReader(r.mapping("beamwidth_deg", {}), f"{where}.beamwidth_deg")
    horizontal = beam.float("horizontal", None)
    vertical = beam.float("vertical", None)
    beam.done()
    if horizontal is not None and not 0.0 < horizontal < 360.0:
        raise ConfigError(f"{where}.beamwidth_deg.horizontal: {horizontal} not in (0, 360); omit it for an omni")
    if vertical is not None and not 0.0 < vertical <= 180.0:
        raise ConfigError(f"{where}.beamwidth_deg.vertical: {vertical} not in (0, 180]")
    max_attenuation = r.float("max_attenuation_db", DEFAULT_MAX_ATTENUATION_DB)
    pointing_data = r.mapping("pointing", None)
    r.done()
    if (horizontal is None and vertical is None) != (pointing_data is None):
        raise ConfigError(f"{where}: an antenna with beamwidth_deg needs pointing, and pointing needs beamwidth_deg")
    pointing = None if pointing_data is None else _pointing(pointing_data, f"{where}.pointing", horizontal)
    return AntennaConfig(gain, horizontal, vertical, max_attenuation, pointing)


def _pointing(data: Mapping[str, Any], where: str, horizontal: float | None) -> FixedPointing | TrackPointing:
    r = ConfigReader(data, where)
    target = r.str("track", None)
    azimuth = r.float("azimuth_deg", None)
    elevation = r.float("elevation_deg", None)
    r.done()
    if target is not None:
        if azimuth is not None or elevation is not None:
            raise ConfigError(f"{where}: track replaces azimuth_deg/elevation_deg")
        return TrackPointing(target)
    if (azimuth is None) != (horizontal is None):
        raise ConfigError(f"{where}: azimuth_deg is required with a horizontal beamwidth and has no effect without one")
    # Without a horizontal beamwidth the azimuth is never read (omnidirectional in azimuth).
    return FixedPointing(LookAngle(azimuth if azimuth is not None else 0.0,
                                   elevation if elevation is not None else 0.0))
