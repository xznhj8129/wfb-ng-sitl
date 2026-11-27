#!/usr/bin/env python3
"""Command-line test GCS for PX4 over a wfb-ng link: link quality, then an optional flight.

Listens for MAVLink on a UDP port (the ground station's MAVLink output), sends GCS heartbeats,
and reports once per second: messages from the autopilot, loss from MAVLink sequence numbers,
TIMESYNC round trip, and wfb-ng's RADIO_STATUS. With --fly it arms, takes off to PX4's default
takeoff altitude, hovers, lands and waits for disarm, timing every command acknowledgement.

Needs pymavlink. Example: gcs_test.py --port 14650 --seconds 30 --fly
"""

from __future__ import annotations

import argparse
import math
import os
import statistics
import sys
import time
from dataclasses import dataclass, field

os.environ["MAVLINK20"] = "1"   # PX4 speaks MAVLink 2; pymavlink picks its message classes at import
from pymavlink import mavutil  # noqa: E402

mav = mavutil.mavlink

HEARTBEAT_INTERVAL_S = 1.0
TIMESYNC_INTERVAL_S = 1.0
COMMAND_TIMEOUT_S = 5.0
TAKEOFF_TIMEOUT_S = 30.0
LAND_TIMEOUT_S = 60.0
HOVER_S = 10.0
TAKEOFF_REACHED_FRACTION = 0.8   # of the target altitude


@dataclass
class LinkStats:
    """Counters for one reporting interval and for the whole run."""
    received: int = 0
    lost: int = 0
    rtts_ms: list[float] = field(default_factory=list)
    total_received: int = 0
    total_lost: int = 0
    all_rtts_ms: list[float] = field(default_factory=list)
    last_seq: dict[int, int] = field(default_factory=dict)   # per component id

    def count(self, msg) -> None:
        comp = msg.get_srcComponent()
        seq = msg.get_seq()
        if comp in self.last_seq:
            gap = (seq - self.last_seq[comp] - 1) % 256
            self.lost += gap
            self.total_lost += gap
        self.last_seq[comp] = seq
        self.received += 1
        self.total_received += 1

    def add_rtt(self, rtt_ms: float) -> None:
        self.rtts_ms.append(rtt_ms)
        self.all_rtts_ms.append(rtt_ms)

    def reset_interval(self) -> None:
        self.received = self.lost = 0
        self.rtts_ms = []


def loss_percent(received: int, lost: int) -> float:
    return 100.0 * lost / (received + lost) if received + lost else 0.0


class TestGcs:
    def __init__(self, port: int, sysid: int):
        self.sysid = sysid
        self.conn = mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}", source_system=255,
                                               source_component=mav.MAV_COMP_ID_MISSIONPLANNER)
        self.stats = LinkStats()
        self.next_heartbeat = 0.0
        self.next_timesync = 0.0
        self.next_report = time.monotonic() + 1.0
        self.radio_status = None
        self.position = None
        self.heartbeat = None
        self.armed = False
        self.landed_state = mav.MAV_LANDED_STATE_UNDEFINED
        self.acks: dict[int, object] = {}
        self.texts: list[str] = []

    # --- periodic GCS duties -------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        if now >= self.next_heartbeat:
            self.conn.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
            self.next_heartbeat = now + HEARTBEAT_INTERVAL_S
        if now >= self.next_timesync:
            self.conn.mav.timesync_send(0, time.monotonic_ns())
            self.next_timesync = now + TIMESYNC_INTERVAL_S
        if now >= self.next_report:
            self._report()
            self.next_report = now + 1.0

    def _report(self) -> None:
        s = self.stats
        rtt = f"{statistics.median(s.rtts_ms):6.1f} ms" if s.rtts_ms else "   --   "
        radio = (f"rssi {self.radio_status.rssi} noise {self.radio_status.noise} rxerr {self.radio_status.rxerrors} "
                 f"fixed {self.radio_status.fixed}") if self.radio_status else "no RADIO_STATUS"
        alt = f"alt {self.position.relative_alt / 1000:5.1f} m" if self.position else "alt   --  "
        state = "ARMED" if self.armed else "disarmed"
        print(f"{s.received:4d} msg/s  loss {loss_percent(s.received, s.lost):5.1f} %  rtt {rtt}  {alt}  {state}  {radio}")
        s.reset_interval()

    # --- receiving --------------------------------------------------------------------------
    def poll(self, timeout: float = 0.1):
        self._tick()
        msg = self.conn.recv_match(blocking=True, timeout=timeout)
        if msg is None or isinstance(msg, mav.MAVLink_bad_data):
            return None
        if msg.get_srcSystem() == self.sysid:
            self.stats.count(msg)
            self._handle_autopilot(msg)
        elif isinstance(msg, mav.MAVLink_radio_status_message):
            self.radio_status = msg
        return msg

    def _handle_autopilot(self, msg) -> None:
        if isinstance(msg, mav.MAVLink_heartbeat_message):
            self.heartbeat = msg
            self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        elif isinstance(msg, mav.MAVLink_global_position_int_message):
            self.position = msg
        elif isinstance(msg, mav.MAVLink_extended_sys_state_message):
            self.landed_state = msg.landed_state
        elif isinstance(msg, mav.MAVLink_command_ack_message):
            self.acks[msg.command] = msg
        elif isinstance(msg, mav.MAVLink_statustext_message):
            self.texts.append(msg.text)
            print(f"  PX4: {msg.text}")
        elif isinstance(msg, mav.MAVLink_timesync_message) and msg.tc1 != 0:
            self.stats.add_rtt((time.monotonic_ns() - msg.ts1) / 1e6)

    def run_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()

    def wait_until(self, condition, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.poll()
            if condition():
                return True
        return False

    def wait_heartbeat(self, timeout: float) -> bool:
        return self.wait_until(lambda: self.heartbeat is not None, timeout)

    # --- commands ---------------------------------------------------------------------------
    def command(self, command: int, *params: float) -> tuple[int | None, float]:
        """Send COMMAND_LONG, retry until COMMAND_ACK; return (result, seconds to the ack)."""
        p = list(params) + [0.0] * (7 - len(params))
        self.acks.pop(command, None)
        start = time.monotonic()
        for confirmation in range(3):
            self.conn.mav.command_long_send(self.sysid, mav.MAV_COMP_ID_AUTOPILOT1, command, confirmation, *p)
            if self.wait_until(lambda: command in self.acks, COMMAND_TIMEOUT_S / 3):
                return self.acks[command].result, time.monotonic() - start
        return None, time.monotonic() - start


def describe_result(result: int | None) -> str:
    return "no ack" if result is None else mav.enums["MAV_RESULT"][result].name


def fly(gcs: TestGcs) -> bool:
    print("--- arm")
    result, dt = gcs.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    print(f"  ack {describe_result(result)} after {dt * 1000:.0f} ms")
    if result != mav.MAV_RESULT_ACCEPTED:
        return False

    print("--- takeoff (PX4 default altitude)")
    result, dt = gcs.command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
    print(f"  ack {describe_result(result)} after {dt * 1000:.0f} ms")
    if result != mav.MAV_RESULT_ACCEPTED:
        return False
    target_m = 2.5   # PX4 MIS_TAKEOFF_ALT default; reached when within TAKEOFF_REACHED_FRACTION
    start = time.monotonic()
    if not gcs.wait_until(lambda: gcs.position is not None
                          and gcs.position.relative_alt / 1000 >= target_m * TAKEOFF_REACHED_FRACTION, TAKEOFF_TIMEOUT_S):
        print("  did not climb")
        return False
    print(f"  climbing past {target_m * TAKEOFF_REACHED_FRACTION:.1f} m after {time.monotonic() - start:.1f} s")

    print(f"--- hover {HOVER_S:.0f} s")
    gcs.run_for(HOVER_S)

    print("--- land")
    result, dt = gcs.command(mav.MAV_CMD_NAV_LAND, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
    print(f"  ack {describe_result(result)} after {dt * 1000:.0f} ms")
    if result != mav.MAV_RESULT_ACCEPTED:
        return False
    start = time.monotonic()
    if not gcs.wait_until(lambda: not gcs.armed, LAND_TIMEOUT_S):
        print("  still armed")
        return False
    print(f"  landed and disarmed after {time.monotonic() - start:.1f} s")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=14650, help="UDP port the ground station sends MAVLink to")
    ap.add_argument("--seconds", type=float, default=20, help="link measurement before (and after) the flight")
    ap.add_argument("--fly", action="store_true", help="arm, take off, hover, land")
    ap.add_argument("--sysid", type=int, default=1, help="autopilot system id (PX4 SITL: instance + 1)")
    args = ap.parse_args()

    gcs = TestGcs(args.port, args.sysid)
    print(f"waiting for the autopilot on udp {args.port}")
    if not gcs.wait_heartbeat(30):
        print("no heartbeat from the autopilot")
        return 1
    hb = gcs.heartbeat
    print(f"autopilot sys {args.sysid}: {mav.enums['MAV_TYPE'][hb.type].name}, {mav.enums['MAV_AUTOPILOT'][hb.autopilot].name}")

    gcs.run_for(args.seconds)
    ok = fly(gcs) if args.fly else True
    if args.fly:
        gcs.run_for(min(args.seconds, 10))

    s = gcs.stats
    rtts = sorted(s.all_rtts_ms)
    p95 = rtts[int(0.95 * (len(rtts) - 1))] if rtts else math.nan
    print(f"=== total {s.total_received} messages, loss {loss_percent(s.total_received, s.total_lost):.2f} %, "
          f"rtt median {statistics.median(rtts) if rtts else math.nan:.1f} ms p95 {p95:.1f} ms over {len(rtts)} timesyncs"
          + (f", flight {'OK' if ok else 'FAILED'}" if args.fly else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
