"""Geographic positions and distances (WGS84 ellipsoid, exact ECEF chord distance)."""

from __future__ import annotations

import math
from dataclasses import dataclass

_WGS84_A = 6378137.0
_WGS84_F = 1 / 298.257223563
_WGS84_E2 = _WGS84_F * (2 - _WGS84_F)


@dataclass(frozen=True)
class GeoPosition:
    lat_deg: float
    lon_deg: float
    alt_m: float           # height above the WGS84 ellipsoid or MSL; only differences matter here

    def ecef(self) -> tuple[float, float, float]:
        lat = math.radians(self.lat_deg)
        lon = math.radians(self.lon_deg)
        n = _WGS84_A / math.sqrt(1 - _WGS84_E2 * math.sin(lat) ** 2)
        x = (n + self.alt_m) * math.cos(lat) * math.cos(lon)
        y = (n + self.alt_m) * math.cos(lat) * math.sin(lon)
        z = (n * (1 - _WGS84_E2) + self.alt_m) * math.sin(lat)
        return x, y, z

    def distance_m(self, other: "GeoPosition") -> float:
        return math.dist(self.ecef(), other.ecef())

    def interpolate(self, other: "GeoPosition", fraction: float) -> "GeoPosition":
        """Linear interpolation in lat/lon/alt; adequate for track segments of a few km."""
        return GeoPosition(
            self.lat_deg + (other.lat_deg - self.lat_deg) * fraction,
            self.lon_deg + (other.lon_deg - self.lon_deg) * fraction,
            self.alt_m + (other.alt_m - self.alt_m) * fraction,
        )
