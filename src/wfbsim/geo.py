"""Geographic positions, distances and look angles (WGS84 ellipsoid, exact ECEF geometry)."""

from __future__ import annotations

import math
from dataclasses import dataclass

_WGS84_A = 6378137.0
_WGS84_F = 1 / 298.257223563
_WGS84_E2 = _WGS84_F * (2 - _WGS84_F)


@dataclass(frozen=True)
class LookAngle:
    """A direction seen from a point: azimuth clockwise from true north, elevation above the local
    horizontal plane (perpendicular to the ellipsoid normal)."""

    azimuth_deg: float
    elevation_deg: float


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

    def look_angle(self, other: "GeoPosition") -> LookAngle:
        """Direction from this position to `other`, in this position's local east-north-up frame."""
        x0, y0, z0 = self.ecef()
        x1, y1, z1 = other.ecef()
        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
        lat = math.radians(self.lat_deg)
        lon = math.radians(self.lon_deg)
        east = -math.sin(lon) * dx + math.cos(lon) * dy
        north = -math.sin(lat) * math.cos(lon) * dx - math.sin(lat) * math.sin(lon) * dy + math.cos(lat) * dz
        up = math.cos(lat) * math.cos(lon) * dx + math.cos(lat) * math.sin(lon) * dy + math.sin(lat) * dz
        return LookAngle(math.degrees(math.atan2(east, north)) % 360.0,
                         math.degrees(math.atan2(up, math.hypot(east, north))))

    def interpolate(self, other: "GeoPosition", fraction: float) -> "GeoPosition":
        """Linear interpolation in lat/lon/alt; adequate for track segments of a few km."""
        return GeoPosition(
            self.lat_deg + (other.lat_deg - self.lat_deg) * fraction,
            self.lon_deg + (other.lon_deg - self.lon_deg) * fraction,
            self.alt_m + (other.alt_m - self.alt_m) * fraction,
        )
