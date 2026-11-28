"""The network between a tower (simulated node) and its ground station (CONTRACT.md §3.5)."""

from __future__ import annotations

import random
from dataclasses import dataclass
from enum import Enum


@dataclass(frozen=True)
class BackhaulConfig:
    latency_s: float     # one-way base delay
    jitter_s: float      # scale of the extra delay |N(0, 1)|·jitter
    loss: float          # probability that a datagram is lost


class BackhaulPreset(Enum):
    LAN = "lan"
    CABLE = "cable"
    FIVE_G = "5g"
    LTE = "lte"
    STARLINK = "starlink"


# Rough typical one-way figures, placeholders to calibrate (like the radio profiles).
PRESETS: dict[BackhaulPreset, BackhaulConfig] = {
    BackhaulPreset.LAN: BackhaulConfig(latency_s=0.0002, jitter_s=0.0001, loss=0.0),
    BackhaulPreset.CABLE: BackhaulConfig(latency_s=0.010, jitter_s=0.003, loss=0.001),
    BackhaulPreset.FIVE_G: BackhaulConfig(latency_s=0.012, jitter_s=0.005, loss=0.002),
    BackhaulPreset.LTE: BackhaulConfig(latency_s=0.035, jitter_s=0.015, loss=0.005),
    BackhaulPreset.STARLINK: BackhaulConfig(latency_s=0.030, jitter_s=0.010, loss=0.01),
}
DEFAULT_PRESET = BackhaulPreset.LAN


class Backhaul:
    """Draws per-datagram delays and losses for every node's backhaul, from one seeded stream."""

    def __init__(self, seed: int) -> None:
        self._rng = random.Random(seed)

    def delay_s(self, config: BackhaulConfig) -> float | None:
        """Delay for one datagram, or None when it is lost."""
        if config.loss > 0.0 and self._rng.random() < config.loss:
            return None
        return config.latency_s + abs(self._rng.gauss(0.0, 1.0)) * config.jitter_s
