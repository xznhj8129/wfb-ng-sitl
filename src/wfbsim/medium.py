"""The radio medium (CONTRACT.md §3): signal, reception, airtime and CSMA/CA, in a real-time discrete-event clock."""

from __future__ import annotations

import asyncio
import heapq
import itertools
import logging
import math
import random
from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable

from .antenna import FixedPointing, TrackPointing
from .backhaul import Backhaul
from .geo import GeoPosition, LookAngle
from .phy import CW_MIN, ChannelTiming, PhyError, channel_timing, frame_airtime_s
from .profiles import Undecodable
from .propagation import RicianFading, path_loss_db
from .scenario import MediumConfig, NodeConfig
from .stations import NodeBinding
from .stats import ChannelCounters, NodeCounters, RxOutcome, TxOutcome
from .wire import ForwarderHeader, InjectionDatagram

log = logging.getLogger(__name__)

_SLOT_EPSILON = 1e-6   # absorbs float error when a start falls exactly on a slot boundary
_HISTORY_S = 0.2       # transmissions kept for overlap checks (longest wfb frame ≈ 10 ms at MCS0/10 MHz)

_UNDECODABLE_OUTCOME = {
    Undecodable.LDPC: RxOutcome.UNDECODABLE_LDPC,
    Undecodable.VHT: RxOutcome.UNDECODABLE_VHT,
    Undecodable.BANDWIDTH: RxOutcome.UNDECODABLE_BANDWIDTH,
    Undecodable.STREAMS: RxOutcome.UNDECODABLE_STREAMS,
    Undecodable.MCS: RxOutcome.UNDECODABLE_MCS,
}


class EventScheduler:
    """Discrete events executed in timestamp order, paced to the asyncio loop's monotonic clock.

    Decisions use event timestamps, never the (jittery) moment a callback actually runs. External
    inputs are posted at max(wall clock, last event time) so they never precede executed events.
    """

    def __init__(self, loop: asyncio.AbstractEventLoop, on_error: Callable[[BaseException], None]) -> None:
        self._loop = loop
        self._on_error = on_error
        self._heap: list[tuple[float, int, Callable[..., None], tuple]] = []
        self._seq = itertools.count()
        self._clock = loop.time()
        self._timer: asyncio.TimerHandle | None = None
        self._timer_at = math.inf

    @property
    def now(self) -> float:
        """Timestamp of the event being executed (or the latest one)."""
        return self._clock

    def wall(self) -> float:
        return self._loop.time()

    def at(self, t: float, fn: Callable[..., None], *args) -> None:
        heapq.heappush(self._heap, (max(t, self._clock), next(self._seq), fn, args))
        self._arm()

    def post(self, fn: Callable[..., None], *args) -> None:
        self.post_after(0.0, fn, *args)

    def post_after(self, delay_s: float, fn: Callable[..., None], *args) -> None:
        self.at(max(self._loop.time(), self._clock) + delay_s, fn, *args)

    def _arm(self) -> None:
        if not self._heap:
            return
        first = self._heap[0][0]
        if first < self._timer_at:
            if self._timer is not None:
                self._timer.cancel()
            self._timer_at = first
            self._timer = self._loop.call_at(first, self._run)

    def _run(self) -> None:
        self._timer = None
        self._timer_at = math.inf
        try:
            wall = self._loop.time()
            while self._heap and self._heap[0][0] <= wall:
                t, _seq, fn, args = heapq.heappop(self._heap)
                self._clock = t
                fn(*args)
        except BaseException as exc:          # a failed event means a broken simulation: stop it
            self._on_error(exc)
            return
        self._arm()


class NodeState(Enum):
    IDLE = "idle"                  # nothing queued
    WAIT_IDLE = "wait_idle"        # frame queued, channel sensed busy
    BACKOFF = "backoff"            # DIFS + backoff running
    TRANSMITTING = "transmitting"


@dataclass(eq=False)
class Transmission:
    sender: "RadioNode"
    frame: InjectionDatagram
    start: float
    end: float

    def overlaps(self, start: float, end: float) -> bool:
        return self.start < end and start < self.end


@dataclass(eq=False)
class RadioNode:
    """Medium-side state of one simulated radio."""

    config: NodeConfig
    ip: str
    binding: NodeBinding
    forward: Callable[[bytes, tuple[tuple[str, int], ...]], None]   # send a forwarder datagram
    timing: ChannelTiming = field(init=False)
    queue: deque = field(default_factory=deque)
    state: NodeState = NodeState.IDLE
    generation: int = 0                # invalidates pending contention events
    backoff_slots: int | None = None   # slots left when the current backoff began; None = draw a new backoff
    backoff_begin: float = 0.0         # end of DIFS: slot counting starts here
    backoff_expiry: float = 0.0
    boresight: LookAngle | None = None   # current antenna pointing; None: no pattern, or tracker without a fix yet
    counters: NodeCounters = field(default_factory=NodeCounters)

    def __post_init__(self) -> None:
        self.timing = channel_timing(self.config.width_mhz)
        pointing = self.config.antenna.pointing
        if isinstance(pointing, FixedPointing):
            self.boresight = pointing.boresight

    @property
    def name(self) -> str:
        return self.config.name

    def position(self, now: float) -> GeoPosition | None:
        return self.config.position.position(now)


class Medium:
    def __init__(self, config: MediumConfig, scheduler: EventScheduler, seed: int) -> None:
        self.config = config
        self.scheduler = scheduler
        self._rng = random.Random(seed)
        self._shadowing_rng = random.Random(seed ^ 0x5EED)
        self._fading = RicianFading(config.fading, seed ^ 0xFAD3) if config.fading is not None else None
        self._backhaul = Backhaul(seed ^ 0xBAC4)
        self.nodes: list[RadioNode] = []
        self._by_name: dict[str, RadioNode] = {}
        self._by_channel: dict[int, list[RadioNode]] = {}
        self._history: dict[int, deque[Transmission]] = {}
        self.channel_counters: dict[int, ChannelCounters] = {}
        self._busy_until: dict[int, float] = {}
        self._shadowing: dict[frozenset[str], float] = {}
        # Last link budget per (sender, receiver), valid while both positions and pointings are unchanged.
        self._link_cache: dict[tuple[str, str], tuple[tuple, float | None]] = {}
        self.transmission_listeners: list[Callable[[Transmission], None]] = []

    # ---- setup ---------------------------------------------------------------------------------

    def add_node(self, node: RadioNode) -> None:
        self.nodes.append(node)
        self._by_name[node.name] = node
        self._by_channel.setdefault(node.config.channel, []).append(node)
        self._history.setdefault(node.config.channel, deque())
        self.channel_counters.setdefault(node.config.channel, ChannelCounters())
        self._busy_until.setdefault(node.config.channel, 0.0)

    def finalize(self) -> None:
        """Draw static per-pair shadowing once, in a deterministic order."""
        names = sorted(n.name for n in self.nodes)
        for a, b in itertools.combinations(names, 2):
            sigma = self.config.shadowing_sigma_db
            self._shadowing[frozenset((a, b))] = self._shadowing_rng.gauss(0.0, sigma) if sigma > 0 else 0.0

    # ---- link budget ---------------------------------------------------------------------------

    def rx_power_dbm(self, sender: RadioNode, receiver: RadioNode, now: float) -> float | None:
        """Mean received power (no fading); recomputed only when a position or an antenna pointing changed."""
        a, b = sender.position(now), receiver.position(now)
        if a is None or b is None:
            return None
        self._refresh_tracking(sender, a, now)
        self._refresh_tracking(receiver, b, now)
        key = (a, b, sender.boresight, receiver.boresight)
        cached = self._link_cache.get((sender.name, receiver.name))
        if cached is not None and cached[0] == key:
            return cached[1]
        power = self._link_budget(sender, receiver, a, b)
        self._link_cache[(sender.name, receiver.name)] = (key, power)
        return power

    def _link_budget(self, sender: RadioNode, receiver: RadioNode, a: GeoPosition, b: GeoPosition) -> float | None:
        tx_gain = self._antenna_gain_dbi(sender, a, b)
        rx_gain = self._antenna_gain_dbi(receiver, b, a)
        if tx_gain is None or rx_gain is None:
            return None
        path_loss = path_loss_db(a, b, sender.config.freq_mhz, self.config.ground)
        return (sender.config.tx_power_dbm + tx_gain + rx_gain
                - path_loss - self.config.extra_path_loss_db - self._shadowing[frozenset((sender.name, receiver.name))])

    def _refresh_tracking(self, node: RadioNode, own: GeoPosition, now: float) -> None:
        """Point a tracking antenna at its target's current position; without a fix it holds its last pointing."""
        pointing = node.config.antenna.pointing
        if isinstance(pointing, TrackPointing):
            target = self._by_name[pointing.target].position(now)
            if target is not None:
                node.boresight = own.look_angle(target)

    def _antenna_gain_dbi(self, node: RadioNode, own: GeoPosition, toward: GeoPosition) -> float | None:
        """`node`'s antenna gain in the direction of `toward`; None while a tracker has never had a target fix."""
        antenna = node.config.antenna
        if antenna.pointing is None:
            return antenna.gain_dbi
        if node.boresight is None:
            return None
        return antenna.gain_toward(node.boresight, own.look_angle(toward))

    def _senses(self, node: RadioNode, tx: Transmission, now: float) -> bool:
        power = self.rx_power_dbm(tx.sender, node, now)
        if power is None:
            return False
        threshold = self.config.carrier_sense_dbm
        if threshold is None:
            threshold = node.config.radio.sensitivity_dbm[0]
        return power >= threshold

    def _sensed_busy_end(self, node: RadioNode, now: float) -> float:
        busy_end = now
        for tx in self._history[node.config.channel]:
            if tx.sender is not node and tx.start <= now < tx.end and self._senses(node, tx, now):
                busy_end = max(busy_end, tx.end)
        return busy_end

    # ---- transmit side -------------------------------------------------------------------------

    def offer(self, node: RadioNode, frame: InjectionDatagram) -> None:
        """A station handed `frame` to `node` (called from the network); it arrives after the node's backhaul."""
        delay = self._backhaul.delay_s(node.config.backhaul)
        if delay is None:
            node.counters.tx[TxOutcome.DROP_BACKHAUL] += 1
            return
        self.scheduler.post_after(delay, self._enqueue, node, frame)

    def _enqueue(self, node: RadioNode, frame: InjectionDatagram) -> None:
        if len(node.queue) >= self.config.queue_frames:
            node.counters.tx[TxOutcome.DROP_QUEUE_FULL] += 1
            return
        node.queue.append(frame)
        node.counters.tx[TxOutcome.QUEUED] += 1
        if node.state is NodeState.IDLE:
            self._contend(node)

    def _contend(self, node: RadioNode) -> None:
        now = self.scheduler.now
        node.generation += 1
        busy_end = self._sensed_busy_end(node, now)
        if busy_end > now:
            node.state = NodeState.WAIT_IDLE
            self.scheduler.at(busy_end, self._resume, node, node.generation)
            return
        if node.backoff_slots is None:
            node.backoff_slots = self._rng.randint(0, CW_MIN)
        node.state = NodeState.BACKOFF
        node.backoff_begin = now + node.timing.difs_s
        node.backoff_expiry = node.backoff_begin + node.backoff_slots * node.timing.slot_s
        self.scheduler.at(node.backoff_expiry, self._backoff_done, node, node.generation)

    def _resume(self, node: RadioNode, generation: int) -> None:
        if generation == node.generation:
            self._contend(node)

    def _backoff_done(self, node: RadioNode, generation: int) -> None:
        if generation == node.generation:
            self._transmit(node)

    def _transmit(self, node: RadioNode) -> None:
        now = self.scheduler.now
        frame = node.queue.popleft()
        node.backoff_slots = None
        if node.position(now) is None:
            node.counters.tx[TxOutcome.DROP_NO_POSITION] += 1
            self._after_frame(node)
            return
        try:
            airtime = frame_airtime_s(frame.phy, frame.mpdu_bytes, node.config.width_mhz)
        except PhyError as exc:
            node.counters.tx[TxOutcome.DROP_PHY] += 1
            log.error("node %s cannot transmit %s: %s", node.name, frame.channel, exc)
            self._after_frame(node)
            return

        tx = Transmission(node, frame, now, now + airtime)
        channel = node.config.channel
        history = self._history[channel]
        history.append(tx)
        while history and history[0].end < now - _HISTORY_S:
            history.popleft()
        node.state = NodeState.TRANSMITTING
        node.counters.tx[TxOutcome.SENT] += 1
        counters = self.channel_counters[channel]
        counters.frames += 1
        counters.airtime_s += airtime
        counters.busy_s += max(0.0, tx.end - max(tx.start, self._busy_until[channel]))
        self._busy_until[channel] = max(self._busy_until[channel], tx.end)
        for listener in self.transmission_listeners:
            listener(tx)

        # DCF: contenders that sense this transmission freeze their backoff, keeping the slots not yet
        # counted down (only completed idle slots count; a slot interrupted by DIFS or by this start
        # does not). A contender whose counter reaches zero at this slot boundary transmits in the
        # same slot and collides.
        for other in self._by_channel[channel]:
            if other is node or other.state is not NodeState.BACKOFF or not self._senses(other, tx, now):
                continue
            assert other.backoff_slots is not None      # drawn when the node entered BACKOFF
            idle_slots = max(0, math.floor((now - other.backoff_begin) / other.timing.slot_s + _SLOT_EPSILON))
            remaining = other.backoff_slots - idle_slots
            if remaining <= 0:
                continue
            other.backoff_slots = remaining
            other.generation += 1
            other.state = NodeState.WAIT_IDLE
            self.scheduler.at(tx.end, self._resume, other, other.generation)

        self.scheduler.at(tx.end, self._transmission_end, tx)

    def _transmission_end(self, tx: Transmission) -> None:
        # Every channel's transmissions can interfere (adjacent-channel rejection in _reception); the set
        # overlapping this frame is the same for every receiver.
        overlapping = [o for history in self._history.values() for o in history
                       if o is not tx and o.overlaps(tx.start, tx.end)]
        for receiver in self._by_channel[tx.sender.config.channel]:
            if receiver is not tx.sender:
                self._receive(tx, receiver, overlapping)
        self._after_frame(tx.sender)

    def _after_frame(self, node: RadioNode) -> None:
        node.state = NodeState.IDLE
        if node.queue:
            self._contend(node)

    # ---- receive side --------------------------------------------------------------------------

    def _receive(self, tx: Transmission, rx: RadioNode, overlapping: list[Transmission]) -> None:
        now = self.scheduler.now
        outcome = self._reception(tx, rx, now, overlapping)
        rx.counters.rx[outcome] += 1

    def _reception(self, tx: Transmission, rx: RadioNode, now: float, overlapping: list[Transmission]) -> RxOutcome:
        frame = tx.frame
        signal_dbm = self.rx_power_dbm(tx.sender, rx, now)
        if signal_dbm is None:
            return RxOutcome.NO_POSITION
        if rx.config.width_mhz != tx.sender.config.width_mhz:
            return RxOutcome.WIDTH_MISMATCH

        if any(o.sender is rx for o in overlapping):        # its own transmission makes it deaf (half duplex)
            return RxOutcome.HALF_DUPLEX
        reason = rx.config.radio.undecodable_reason(frame.phy)
        if reason is not None:
            return _UNDECODABLE_OUTCOME[reason]

        profile = rx.config.radio
        noise_dbm = profile.noise_dbm(rx.config.width_mhz)
        noise_mw = 10 ** (noise_dbm / 10)
        interference_mw = 0.0
        acr = self.config.adjacent_channel_rejection
        for other in overlapping:
            power = self.rx_power_dbm(other.sender, rx, now)
            if power is not None:
                power -= acr.rejection_db(other.sender.config.freq_mhz, other.sender.config.width_mhz,
                                          rx.config.freq_mhz, rx.config.width_mhz)
                interference_mw += 10 ** (power / 10)

        jitter = self.config.rssi_jitter_db
        rssi = [signal_dbm
                + (self._fading.gain_db(tx.sender.name, rx.name, chain, now) if self._fading is not None else 0.0)
                + (self._rng.gauss(0.0, jitter) if jitter > 0 else 0.0)
                for chain in range(profile.rx_chains)]
        signal_mw = sum(10 ** (r / 10) for r in rssi)               # maximal-ratio combining
        sinr_db = 10 * math.log10(signal_mw / (noise_mw + interference_mw))
        snr_db = 10 * math.log10(signal_mw / noise_mw)

        draw = self._rng.random()
        if draw < profile.packet_error_rate(sinr_db, frame.phy, frame.mpdu_bytes):
            clean_per = profile.packet_error_rate(snr_db, frame.phy, frame.mpdu_bytes)
            return RxOutcome.COLLISION if draw >= clean_per else RxOutcome.SIGNAL

        aggregators = rx.binding.aggregators_for(frame.channel)
        if not aggregators:
            return RxOutcome.IGNORED
        header = ForwarderHeader(
            rssi_dbm=tuple(round(r) for r in rssi),
            noise_dbm=(round(noise_dbm),) * profile.rx_chains,
            freq_mhz=rx.config.freq_mhz,
            mcs_index=frame.phy.mcs_index,
            bandwidth_mhz=frame.phy.bandwidth_mhz,
        )
        delay = self._backhaul.delay_s(rx.config.backhaul)
        if delay is None:
            return RxOutcome.LOST_BACKHAUL
        self.scheduler.at(now + delay, rx.forward, header.pack() + frame.payload, aggregators)
        return RxOutcome.DELIVERED
