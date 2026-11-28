"""Per-node and per-channel counters (CONTRACT.md §6)."""

from __future__ import annotations

import json
import logging
from collections import Counter
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import IO, Iterable

log = logging.getLogger(__name__)


class TxOutcome(Enum):
    QUEUED = "queued"
    SENT = "sent"
    DROP_QUEUE_FULL = "drop_queue_full"
    DROP_NO_POSITION = "drop_no_position"
    DROP_PHY = "drop_phy"                  # frame PHY does not fit the node's channel
    DROP_BACKHAUL = "drop_backhaul"        # lost between the station and the node (§3.5)


class RxOutcome(Enum):
    DELIVERED = "delivered"                # decoded and forwarded to the station
    IGNORED = "ignored"                    # decoded, but no stream of this station uses that channel_id
    SIGNAL = "lost_signal"
    COLLISION = "lost_collision"
    HALF_DUPLEX = "lost_half_duplex"
    NO_POSITION = "lost_no_position"
    WIDTH_MISMATCH = "lost_width_mismatch"
    UNDECODABLE_LDPC = "undecodable_ldpc"
    UNDECODABLE_VHT = "undecodable_vht"
    UNDECODABLE_BANDWIDTH = "undecodable_bandwidth"
    UNDECODABLE_STREAMS = "undecodable_streams"
    UNDECODABLE_MCS = "undecodable_mcs"
    LOST_BACKHAUL = "lost_backhaul"        # decoded, lost between the node and the station (§3.5)


@dataclass
class NodeCounters:
    tx: Counter = field(default_factory=Counter)
    rx: Counter = field(default_factory=Counter)

    def snapshot(self) -> "NodeCounters":
        return NodeCounters(tx=Counter(self.tx), rx=Counter(self.rx))

    def minus(self, earlier: "NodeCounters") -> "NodeCounters":
        return NodeCounters(tx=self.tx - earlier.tx, rx=self.rx - earlier.rx)


@dataclass
class ChannelCounters:
    frames: int = 0
    airtime_s: float = 0.0     # sum of frame durations (collided frames overlap, so this can exceed time)
    busy_s: float = 0.0        # time the channel carried at least one transmission (union)

    def snapshot(self) -> "ChannelCounters":
        return ChannelCounters(self.frames, self.airtime_s, self.busy_s)

    def minus(self, earlier: "ChannelCounters") -> "ChannelCounters":
        return ChannelCounters(self.frames - earlier.frames, self.airtime_s - earlier.airtime_s,
                               self.busy_s - earlier.busy_s)


class StatsReporter:
    """Writes interval and final statistics as log lines and JSON lines."""

    def __init__(self, jsonl_path: Path) -> None:
        self._out: IO[str] = jsonl_path.open("a", encoding="utf-8")
        self._last_nodes: dict[str, NodeCounters] = {}
        self._last_channels: dict[int, ChannelCounters] = {}

    def report(self, t: float, interval_s: float, nodes: Iterable[tuple[str, NodeCounters]],
               channels: Iterable[tuple[int, ChannelCounters]]) -> None:
        """Log and record what happened since the previous report."""
        node_deltas = []
        for name, counters in nodes:
            node_deltas.append((name, counters.minus(self._last_nodes.get(name, NodeCounters()))))
            self._last_nodes[name] = counters.snapshot()
        channel_deltas = []
        for channel, counters in channels:
            channel_deltas.append((channel, counters.minus(self._last_channels.get(channel, ChannelCounters()))))
            self._last_channels[channel] = counters.snapshot()
        self._emit("interval", t, interval_s, node_deltas, channel_deltas)

    def summary(self, t: float, elapsed_s: float, nodes: Iterable[tuple[str, NodeCounters]],
                channels: Iterable[tuple[int, ChannelCounters]]) -> None:
        """Log and record the cumulative totals of the whole run."""
        self._emit("total", t, elapsed_s, list(nodes), list(channels))

    def _emit(self, kind: str, t: float, span_s: float, nodes: list[tuple[str, NodeCounters]],
              channels: list[tuple[int, ChannelCounters]]) -> None:
        node_rows = {}
        for name, counters in nodes:
            node_rows[name] = {"tx": {k.value: v for k, v in counters.tx.items()},
                               "rx": {k.value: v for k, v in counters.rx.items()}}
            log.info("%s %-12s tx %s | rx %s", kind, name, _fmt(counters.tx), _fmt(counters.rx))
        channel_rows = {}
        for channel, counters in channels:
            busy = counters.busy_s / span_s if span_s > 0 else 0.0
            overlap = (counters.airtime_s - counters.busy_s) / counters.airtime_s if counters.airtime_s > 0 else 0.0
            channel_rows[str(channel)] = {"frames": counters.frames, "airtime_s": round(counters.airtime_s, 4),
                                          "busy_s": round(counters.busy_s, 4), "busy": round(busy, 4),
                                          "overlapped_airtime": round(overlap, 4)}
            log.info("%s channel %-4d %6.0f frames/s  busy %5.1f %%  overlapped airtime %4.1f %%", kind, channel,
                     counters.frames / span_s if span_s > 0 else 0.0, 100 * busy, 100 * overlap)
        self._out.write(json.dumps({"kind": kind, "t": round(t, 3), "span_s": round(span_s, 3),
                                    "nodes": node_rows, "channels": channel_rows}) + "\n")
        self._out.flush()

    def close(self) -> None:
        self._out.close()


def _fmt(counter: Counter) -> str:
    return " ".join(f"{k.value}={v}" for k, v in sorted(counter.items(), key=lambda kv: kv[0].value) if v) or "-"
