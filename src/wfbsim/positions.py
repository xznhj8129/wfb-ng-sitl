"""Where a simulated node is: fixed, a scripted track, live from an MPFC bus, or from a PX4 SIH SITL instance."""

from __future__ import annotations

import json
import logging
import threading
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Mapping

import paho.mqtt.client as mqtt
from pymavlink import mavutil

from .config_reader import ConfigError, ConfigReader
from .geo import GeoPosition

log = logging.getLogger(__name__)


class PositionKind(Enum):
    STATIC = "static"
    WAYPOINTS = "waypoints"
    MPFC = "mpfc"
    PX4_SIH = "px4_sih"


class TrackEnd(Enum):
    HOLD = "hold"      # stay at the last waypoint
    LOOP = "loop"      # start over from the first waypoint


class PositionSource(ABC):
    """`position()` returns the current position, or None when the source has no current fix."""

    def start(self, t0: float) -> None:
        """Called once when the simulation starts; `t0` is the medium clock at start."""

    def stop(self) -> None:
        pass

    @abstractmethod
    def position(self, now: float) -> GeoPosition | None:
        ...


@dataclass
class StaticPosition(PositionSource):
    fix: GeoPosition

    def position(self, now: float) -> GeoPosition | None:
        return self.fix


@dataclass(frozen=True)
class Waypoint:
    t_s: float            # seconds after simulation start
    at: GeoPosition


class WaypointTrack(PositionSource):
    """Piecewise-linear track through timed waypoints."""

    def __init__(self, waypoints: tuple[Waypoint, ...], end: TrackEnd) -> None:
        if len(waypoints) < 2:
            raise ConfigError("a waypoint track needs at least two waypoints")
        if any(b.t_s <= a.t_s for a, b in zip(waypoints, waypoints[1:])):
            raise ConfigError("waypoint times must increase strictly")
        self.waypoints = waypoints
        self.end = end
        self._t0 = 0.0

    def start(self, t0: float) -> None:
        self._t0 = t0

    def position(self, now: float) -> GeoPosition | None:
        first, last = self.waypoints[0], self.waypoints[-1]
        t = now - self._t0
        if self.end is TrackEnd.LOOP:
            t = first.t_s + (t - first.t_s) % (last.t_s - first.t_s)
        if t <= first.t_s:
            return first.at
        if t >= last.t_s:
            return last.at
        for a, b in zip(self.waypoints, self.waypoints[1:]):
            if a.t_s <= t <= b.t_s:
                return a.at.interpolate(b.at, (t - a.t_s) / (b.t_s - a.t_s))
        raise AssertionError("unreachable: t inside the track span")


@dataclass(frozen=True)
class MpfcPosition:
    """Payload of MPFC's UAV.State.Navigation.Position (mpfc protocols/uav.yaml)."""

    lat_deg: float
    lon_deg: float
    abs_alt_m: float

    @classmethod
    def from_envelope(cls, envelope: Mapping[str, Any]) -> "MpfcPosition":
        # MPFC bus envelope: {"client", "topic", "time", "data"}; data fields per the Position struct.
        data = envelope["data"]
        return cls(lat_deg=float(data["LatDeg"]), lon_deg=float(data["LonDeg"]), abs_alt_m=float(data["AbsAltM"]))


class MpfcBusPosition(PositionSource):
    """Follows one vehicle's position from its MPFC MQTT bus (e.g. driven by PX4/INAV SITL)."""

    def __init__(self, host: str, port: int, topic: str, stale_after_s: float, clock: Callable[[], float]) -> None:
        self.host = host
        self.port = port
        self.topic = topic
        self.stale_after_s = stale_after_s
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: tuple[float, GeoPosition] | None = None
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"wfbsim-{topic}")
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message

    def start(self, t0: float) -> None:
        self._client.connect(self.host, self.port)
        self._client.loop_start()

    def stop(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def _on_connect(self, client: mqtt.Client, userdata: Any, flags: Any, reason: Any, properties: Any) -> None:
        if reason.is_failure:
            log.error("MPFC bus %s:%d refused connection: %s", self.host, self.port, reason)
            return
        client.subscribe(self.topic)

    def _on_message(self, client: mqtt.Client, userdata: Any, message: mqtt.MQTTMessage) -> None:
        try:
            fix = MpfcPosition.from_envelope(json.loads(message.payload))
        except (ValueError, KeyError, TypeError) as exc:
            log.error("unreadable MPFC position on %s: %r (%s)", message.topic, message.payload[:200], exc)
            return
        with self._lock:
            self._latest = (self._clock(), GeoPosition(fix.lat_deg, fix.lon_deg, fix.abs_alt_m))

    def position(self, now: float) -> GeoPosition | None:
        with self._lock:
            latest = self._latest
        if latest is None or now - latest[0] > self.stale_after_s:
            return None
        return latest[1]


class Px4SihPosition(PositionSource):
    """Follows a PX4 SIH SITL instance: SIH sends its true state as MAVLink HIL_STATE_QUATERNION to UDP
    127.0.0.1:19410 + instance (lat/lon in 1e-7 degrees, alt in mm above MSL)."""

    def __init__(self, port: int, stale_after_s: float, clock: Callable[[], float]) -> None:
        self.port = port
        self.stale_after_s = stale_after_s
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: tuple[float, GeoPosition] | None = None
        self._running = threading.Event()
        self._thread: threading.Thread | None = None
        self._conn: Any = None

    def start(self, t0: float) -> None:
        self._conn = mavutil.mavlink_connection(f"udpin:127.0.0.1:{self.port}")
        self._running.set()
        self._thread = threading.Thread(target=self._receive, name=f"px4-sih-{self.port}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._conn is not None:
            self._conn.close()

    def _receive(self) -> None:
        hil_state = mavutil.mavlink.MAVLINK_MSG_ID_HIL_STATE_QUATERNION
        while self._running.is_set():
            msg = self._conn.recv_match(blocking=True, timeout=0.5)
            if msg is None or msg.get_msgId() != hil_state:
                continue
            fix = GeoPosition(msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0)
            with self._lock:
                self._latest = (self._clock(), fix)

    def position(self, now: float) -> GeoPosition | None:
        with self._lock:
            latest = self._latest
        if latest is None or now - latest[0] > self.stale_after_s:
            return None
        return latest[1]


def _geo(r: ConfigReader) -> GeoPosition:
    pos = GeoPosition(r.float("lat"), r.float("lon"), r.float("alt_m"))
    r.done()
    return pos


def _static(r: ConfigReader, clock: Callable[[], float]) -> PositionSource:
    return StaticPosition(_geo(r))


def _waypoints(r: ConfigReader, clock: Callable[[], float]) -> PositionSource:
    end_name = r.str("end", TrackEnd.HOLD.value)
    try:
        end = TrackEnd(end_name)
    except ValueError:
        raise ConfigError(f"waypoints.end: {end_name!r} is not one of {[e.value for e in TrackEnd]}") from None
    points = []
    for i, item in enumerate(r.list("points")):
        pr = ConfigReader(item, f"points[{i}]")
        t_s = pr.float("t_s")
        points.append(Waypoint(t_s, GeoPosition(pr.float("lat"), pr.float("lon"), pr.float("alt_m"))))
        pr.done()
    r.done()
    return WaypointTrack(tuple(points), end)


def _mpfc(r: ConfigReader, clock: Callable[[], float]) -> PositionSource:
    source = MpfcBusPosition(
        host=r.str("host", "127.0.0.1"),
        port=r.int("port", 1883),
        topic=r.str("topic"),
        stale_after_s=r.float("stale_after_s", 3.0),
        clock=clock,
    )
    r.done()
    return source


def _px4_sih(r: ConfigReader, clock: Callable[[], float]) -> PositionSource:
    source = Px4SihPosition(port=r.int("port"), stale_after_s=r.float("stale_after_s", 3.0), clock=clock)
    r.done()
    return source


_LOADERS: dict[PositionKind, Callable[[ConfigReader, Callable[[], float]], PositionSource]] = {
    PositionKind.STATIC: _static,
    PositionKind.WAYPOINTS: _waypoints,
    PositionKind.MPFC: _mpfc,
    PositionKind.PX4_SIH: _px4_sih,
}


def position_source(data: Mapping[str, Any], where: str, clock: Callable[[], float]) -> PositionSource:
    """`data` is a one-key mapping {kind: settings}, e.g. {"static": {"lat": .., "lon": .., "alt_m": ..}}."""
    if not isinstance(data, Mapping) or len(data) != 1:
        raise ConfigError(f"{where}: position must be a mapping with exactly one of "
                          f"{[k.value for k in PositionKind]}")
    (key, settings), = data.items()
    try:
        kind = PositionKind(key)
    except ValueError:
        raise ConfigError(f"{where}: unknown position kind {key!r}") from None
    return _LOADERS[kind](ConfigReader(settings, f"{where}.{key}"), clock)
