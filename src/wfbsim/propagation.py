"""Path loss, adjacent-channel rejection and small-scale fading (CONTRACT.md §3.1)."""

from __future__ import annotations

import cmath
import math
import random
from dataclasses import dataclass
from enum import Enum

from .geo import GeoPosition

SPEED_OF_LIGHT_M_S = 299_792_458.0
MIN_DISTANCE_M = 1.0
MIN_ANTENNA_HEIGHT_M = 0.1          # a node at or below the ground plane is treated as just above it
MIN_TWO_RAY_FIELD = 1e-3            # caps a reflection null at 60 dB below free space

# 802.11 OFDM minimum adjacent / alternate channel rejection (at the lowest rate); real receivers do better.
DEFAULT_ADJACENT_DB = 16.0
DEFAULT_ALTERNATE_DB = 32.0
DEFAULT_BEYOND_DB = 50.0
DEFAULT_GROUND_PERMITTIVITY = 15.0  # average ground
DEFAULT_GROUND_ROUGHNESS_M = 0.0


class Polarization(Enum):
    VERTICAL = "vertical"
    HORIZONTAL = "horizontal"


@dataclass(frozen=True)
class GroundConfig:
    """A flat ground plane for the two-ray model."""

    alt_m: float
    relative_permittivity: float
    polarization: Polarization
    roughness_m: float

    def reflection_coefficient(self, grazing_rad: float) -> float:
        """Fresnel coefficient of a lossless dielectric ground at grazing angle ψ."""
        sin_psi, cos2_psi = math.sin(grazing_rad), math.cos(grazing_rad) ** 2
        root = math.sqrt(self.relative_permittivity - cos2_psi)
        if self.polarization is Polarization.VERTICAL:
            eps_sin = self.relative_permittivity * sin_psi
            return (eps_sin - root) / (eps_sin + root)
        return (sin_psi - root) / (sin_psi + root)

    def roughness_factor(self, grazing_rad: float, wavelength_m: float) -> float:
        """Ament factor: how much of the specular reflection survives a rough surface."""
        return math.exp(-8.0 * (math.pi * self.roughness_m * math.sin(grazing_rad) / wavelength_m) ** 2)


def free_space_loss_db(distance_m: float, freq_mhz: float) -> float:
    return 20 * math.log10(max(distance_m, MIN_DISTANCE_M)) + 20 * math.log10(freq_mhz) - 27.55


def path_loss_db(a: GeoPosition, b: GeoPosition, freq_mhz: float, ground: GroundConfig | None) -> float:
    """Free space, or the two-ray model over `ground` (direct ray plus one ground reflection)."""
    d = max(a.distance_m(b), MIN_DISTANCE_M)
    fspl = free_space_loss_db(d, freq_mhz)
    if ground is None:
        return fspl
    h_a = max(a.alt_m - ground.alt_m, MIN_ANTENNA_HEIGHT_M)
    h_b = max(b.alt_m - ground.alt_m, MIN_ANTENNA_HEIGHT_M)
    horizontal = math.sqrt(max(d * d - (h_a - h_b) ** 2, 0.0))
    reflected = math.hypot(horizontal, h_a + h_b)
    grazing = math.atan2(h_a + h_b, horizontal)
    wavelength = SPEED_OF_LIGHT_M_S / (freq_mhz * 1e6)
    gamma = ground.reflection_coefficient(grazing) * ground.roughness_factor(grazing, wavelength)
    phase = 2 * math.pi * (reflected - d) / wavelength
    field = abs(1 + gamma * (d / reflected) * cmath.exp(-1j * phase))
    return fspl - 20 * math.log10(max(field, MIN_TWO_RAY_FIELD))


@dataclass(frozen=True)
class AdjacentChannelRejection:
    adjacent_db: float
    alternate_db: float
    beyond_db: float

    def rejection_db(self, freq_tx_mhz: float, width_tx_mhz: float, freq_rx_mhz: float, width_rx_mhz: float) -> float:
        half_sum = (width_tx_mhz + width_rx_mhz) / 2
        separation = abs(freq_tx_mhz - freq_rx_mhz)
        if separation < half_sum:
            return 0.0                       # the spectra overlap
        steps = int(separation // half_sum)
        if steps == 1:
            return self.adjacent_db
        if steps == 2:
            return self.alternate_db
        return self.beyond_db


@dataclass(frozen=True)
class FadingConfig:
    k_factor_db: float
    coherence_s: float


class RicianFading:
    """Time-correlated Rician fading per (transmitter, receiver, chain); mean power gain 1."""

    def __init__(self, config: FadingConfig, seed: int) -> None:
        k = 10 ** (config.k_factor_db / 10)
        self._los = math.sqrt(k / (k + 1))
        self._scatter = math.sqrt(1 / (k + 1))
        self._coherence_s = config.coherence_s
        self._rng = random.Random(seed)
        self._state: dict[tuple[str, str, int], tuple[float, complex]] = {}

    def _gaussian(self) -> complex:
        return complex(self._rng.gauss(0.0, 1.0), self._rng.gauss(0.0, 1.0)) / math.sqrt(2.0)

    def gain_db(self, sender: str, receiver: str, chain: int, now: float) -> float:
        key = (sender, receiver, chain)
        previous = self._state.get(key)
        if previous is None:
            g = self._gaussian()
        else:
            last, g_old = previous
            rho = math.exp(-max(now - last, 0.0) / self._coherence_s)
            g = rho * g_old + math.sqrt(1.0 - rho * rho) * self._gaussian()
        self._state[key] = (now, g)
        h = self._los + self._scatter * g
        return 10 * math.log10(max(abs(h) ** 2, 1e-12))
