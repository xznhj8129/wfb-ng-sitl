"""`wfbsim calibrate`: check the medium's access model in pure virtual time, without wfb-ng.

N saturated nodes that all sense each other send identical frames. A correct DCF with a fixed
contention window (wfb-ng injects with NOACK, so CW never grows) must show:
  * one node: channel busy = frame / (frame + DIFS + mean backoff), no collisions;
  * N nodes: per-frame collision probability close to Bianchi's fixed-window value
    p = 1 - (1 - tau)^(N-1), tau = 2 / (CW_MIN + 2)  (i.e. 2/(W+1) with W = CW_MIN+1 slots);
  * no transmission ever starting more than one slot after a sensed one began (CSMA violation).
"""

from __future__ import annotations

import heapq
import itertools
from dataclasses import dataclass, field
from typing import Callable

from .antenna import DEFAULT_MAX_ATTENUATION_DB, AntennaConfig
from .geo import GeoPosition
from .medium import EventScheduler, Medium, RadioNode, Transmission
from .phy import CW_MIN, channel_timing, frame_airtime_s
from .positions import StaticPosition
from .profiles import load_profiles
from .radiotap import PhyMode, PhyParams
from .propagation import DEFAULT_ADJACENT_DB, DEFAULT_ALTERNATE_DB, DEFAULT_BEYOND_DB, AdjacentChannelRejection
from .backhaul import DEFAULT_PRESET, PRESETS
from .scenario import MediumConfig, NodeConfig
from .stations import NodeBinding
from .wire import IEEE80211_HEADER_BYTES, ChannelId, InjectionDatagram

_PAYLOAD_BYTES = 1432          # wfb packet of a ~1400-byte RTP datagram (FEC + crypto headers)
_PHY = PhyParams(PhyMode.HT, mcs_index=1, nss=1, bandwidth_mhz=20, short_gi=False, stbc=True, ldpc=False)
_OFFER_INTERVAL_S = 0.0005     # faster than the channel can serve: every queue stays full
_SPACING_DEG = 0.0003          # ~33 m between nodes: everyone senses everyone
_ANTENNA = AntennaConfig(gain_dbi=2.0, horizontal_beamwidth_deg=None, vertical_beamwidth_deg=None,
                         max_attenuation_db=DEFAULT_MAX_ATTENUATION_DB, pointing=None)   # isotropic


class _VirtualLoop:
    """Just enough of an asyncio loop for EventScheduler, with a clock that jumps."""

    def __init__(self) -> None:
        self._t = 0.0
        self._timers: list[tuple[float, int, "_Handle", Callable[[], None]]] = []
        self._seq = itertools.count()

    def time(self) -> float:
        return self._t

    def call_at(self, when: float, callback: Callable[[], None]) -> "_Handle":
        handle = _Handle()
        heapq.heappush(self._timers, (when, next(self._seq), handle, callback))
        return handle

    def advance_to(self, t: float) -> None:
        while self._timers and self._timers[0][0] <= t:
            when, _seq, handle, callback = heapq.heappop(self._timers)
            if not handle.cancelled:
                self._t = max(self._t, when)
                callback()
        self._t = max(self._t, t)


class _Handle:
    cancelled = False

    def cancel(self) -> None:
        self.cancelled = True


@dataclass
class CalibrationResult:
    nodes: int
    measured_s: float
    frames: int = 0
    collided: int = 0
    violations: int = 0
    busy_s: float = 0.0
    starts: list[Transmission] = field(default_factory=list)

    @property
    def collision_fraction(self) -> float:
        return self.collided / self.frames if self.frames else 0.0

    @property
    def busy_fraction(self) -> float:
        return self.busy_s / self.measured_s


def bianchi_collision_probability(nodes: int) -> float:
    tau = 2 / (CW_MIN + 2)
    return 1 - (1 - tau) ** (nodes - 1)


def run_calibration(nodes: int, seconds: float, seed: int = 1) -> CalibrationResult:
    loop = _VirtualLoop()
    errors: list[BaseException] = []
    scheduler = EventScheduler(loop, on_error=errors.append)   # type: ignore[arg-type]
    medium = Medium(MediumConfig(carrier_sense_dbm=None, extra_path_loss_db=0.0, shadowing_sigma_db=0.0,
                                 rssi_jitter_db=0.0, queue_frames=64, ground=None,
                                 adjacent_channel_rejection=AdjacentChannelRejection(
                                     DEFAULT_ADJACENT_DB, DEFAULT_ALTERNATE_DB, DEFAULT_BEYOND_DB),
                                 fading=None), scheduler, seed)
    profile = load_profiles(None, "calibrate")["rtl8812eu"]
    radios = []
    for i in range(nodes):
        config = NodeConfig(name=f"n{i}", radio=profile, channel=165, freq_mhz=5825, width_mhz=20,
                            antenna=_ANTENNA, tx_power_dbm=profile.tx_power_dbm, tx_enabled=True,
                            backhaul=PRESETS[DEFAULT_PRESET],
                            position=StaticPosition(GeoPosition(36.530440 + i * _SPACING_DEG, -83.216383, 430.0)))
        address = f"127.0.1.{i + 1}"
        radio = RadioNode(config, address, NodeBinding(address, ()), forward=lambda datagram, destinations: None)
        medium.add_node(radio)
        radios.append(radio)
    medium.finalize()

    warmup_s = 0.2
    result = CalibrationResult(nodes=nodes, measured_s=seconds)
    medium.transmission_listeners.append(
        lambda tx: result.starts.append(tx) if warmup_s <= tx.start < warmup_s + seconds else None)

    frame = InjectionDatagram(0, _PHY, ChannelId(1, 0), IEEE80211_HEADER_BYTES + _PAYLOAD_BYTES + 4,
                              bytes(_PAYLOAD_BYTES))
    t = 0.0
    while t < warmup_s + seconds:
        loop.advance_to(t)
        for radio in radios:
            medium.offer(radio, frame)
        t += _OFFER_INTERVAL_S
    loop.advance_to(t + 0.1)
    if errors:
        raise errors[0]

    slot = channel_timing(20).slot_s
    starts = sorted(result.starts, key=lambda tx: tx.start)
    result.frames = len(starts)
    last_end = warmup_s
    for i, tx in enumerate(starts):
        result.busy_s += max(0.0, min(tx.end, warmup_s + seconds) - max(tx.start, last_end))
        last_end = max(last_end, tx.end)
        overlapping = [o for o in starts[max(0, i - nodes):i + nodes + 1] if o is not tx and o.overlaps(tx.start, tx.end)]
        if overlapping:
            result.collided += 1
        result.violations += sum(1 for o in overlapping if o.start < tx.start - slot)
    return result


def describe(result: CalibrationResult) -> str:
    frame_s = frame_airtime_s(_PHY, IEEE80211_HEADER_BYTES + _PAYLOAD_BYTES + 4, 20)
    timing = channel_timing(20)
    expected_busy = frame_s / (frame_s + timing.difs_s + timing.slot_s * CW_MIN / 2)
    line = (f"{result.nodes} node(s): {result.frames / result.measured_s:6.0f} frames/s  busy {100 * result.busy_fraction:5.1f} %  "
            f"collided {100 * result.collision_fraction:5.1f} %  CSMA violations {result.violations}")
    if result.nodes == 1:
        return line + f"   (expected busy {100 * expected_busy:.1f} %, no collisions)"
    return line + f"   (Bianchi fixed-CW: {100 * bianchi_collision_probability(result.nodes):.1f} %)"
