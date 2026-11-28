#!/usr/bin/env python3
"""Lightweight MAVLink vehicles for swarm link tests: point-mass kinematics, no autopilot.

One process flies many vehicles. Each vehicle stands in for a PX4 SITL instance on the same ports,
so make_swarm.py scenarios and gcs_test.py work unchanged:
* MAVLink (v2) on UDP 127.0.0.1:18570+instance, sysid instance+1. Like PX4, it answers whoever
  sent to it first (the vehicle station of wfbsim) and keeps that partner.
* Its true position as HIL_STATE_QUATERNION to UDP 127.0.0.1:19410+instance (what PX4 SIH sends),
  for wfbsim's px4_sih position source. This is local, never on the radio.

Contract
--------
States: DISARMED -> ARMED (on ground) -> TAKEOFF -> HOLD <-> REPOSITION; airborne -> RETURN ->
LANDING; airborne -> LANDING; LANDING -> DISARMED on touchdown.

| Command (COMMAND_LONG or COMMAND_INT)  | Allowed in                  | Effect                                        |
|----------------------------------------|-----------------------------|-----------------------------------------------|
| MAV_CMD_COMPONENT_ARM_DISARM 1 / 0      | DISARMED / ARMED            | arm / disarm; disarm in the air is DENIED     |
| MAV_CMD_NAV_TAKEOFF (alt AMSL or NaN)   | ARMED                       | climb to alt (NaN: DEFAULT_TAKEOFF_ALT_M)     |
| MAV_CMD_DO_REPOSITION (speed, lat, lon, alt) | HOLD, REPOSITION, TAKEOFF | fly there at speed (<=0: CRUISE_M_S), hold |
| MAV_CMD_NAV_RETURN_TO_LAUNCH            | airborne                    | fly to launch at RTL altitude, land           |
| MAV_CMD_NAV_LAND                        | airborne                    | descend in place, disarm on touchdown         |
Every command gets one COMMAND_ACK (ACCEPTED, DENIED for the wrong state, UNSUPPORTED otherwise).
TIMESYNC requests (tc1 = 0) are answered. Motion: horizontal at the commanded speed, vertical at
CLIMB_M_S / DESCENT_M_S, straight lines over a flat earth around the launch point.

Telemetry is lean and event-driven (no 100 Hz stream): the rates of one profile (PROFILES), plus
HEARTBEAT and EXTENDED_SYS_STATE at once when the armed or landed state changes. Messages due in the
same tick leave in one UDP datagram, as PX4 batches them.

Usage: kinematic_vehicles.py VEHICLES_TSV --first-instance K --count N [--profile lean]
VEHICLES_TSV is make_swarm.py's vehicles.tsv (launch points per sysid). Needs pymavlink.
"""

from __future__ import annotations

import argparse
import asyncio
import math
import signal
import socket
import sys
import time
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

from pymavlink.dialects.v20 import common as mavlink

PX4_GCS_PORT_BASE = 18570
PX4_SIH_STATE_PORT_BASE = 19410
GROUND_ALT_M = 400.0
TICK_S = 0.1
HIL_STATE_HZ = 10.0
CRUISE_M_S = 12.0
CLIMB_M_S = 3.0
DESCENT_M_S = 1.5
DEFAULT_TAKEOFF_ALT_M = 2.5
RTL_ALT_M = 60.0               # above launch, PX4's RTL_RETURN_ALT default
ARRIVE_M = 1.0
METRES_PER_DEG_LAT = 111320.0

class Telemetry(Enum):
    HEARTBEAT = mavlink.MAVLINK_MSG_ID_HEARTBEAT
    GLOBAL_POSITION_INT = mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT
    ATTITUDE = mavlink.MAVLINK_MSG_ID_ATTITUDE
    VFR_HUD = mavlink.MAVLINK_MSG_ID_VFR_HUD
    SYS_STATUS = mavlink.MAVLINK_MSG_ID_SYS_STATUS
    EXTENDED_SYS_STATE = mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE
    GPS_RAW_INT = mavlink.MAVLINK_MSG_ID_GPS_RAW_INT
    HOME_POSITION = mavlink.MAVLINK_MSG_ID_HOME_POSITION


# Telemetry profiles: message -> Hz. "px4_low_bandwidth" follows PX4's low_bandwidth mode for the
# messages a quad emits; "lean" is what a swarm link needs.
PROFILES: dict[str, dict[Telemetry, float]] = {
    "lean": {Telemetry.HEARTBEAT: 1.0, Telemetry.GLOBAL_POSITION_INT: 1.0, Telemetry.SYS_STATUS: 0.2,
             Telemetry.EXTENDED_SYS_STATE: 0.2, Telemetry.VFR_HUD: 0.5, Telemetry.GPS_RAW_INT: 0.2,
             Telemetry.HOME_POSITION: 0.1},
    "px4_low_bandwidth": {Telemetry.HEARTBEAT: 1.0, Telemetry.GLOBAL_POSITION_INT: 2.0, Telemetry.ATTITUDE: 4.0,
                          Telemetry.VFR_HUD: 4.0, Telemetry.SYS_STATUS: 0.5, Telemetry.EXTENDED_SYS_STATE: 0.5,
                          Telemetry.GPS_RAW_INT: 1.0, Telemetry.HOME_POSITION: 0.5},
}


class State(Enum):
    DISARMED = "disarmed"
    ARMED = "armed"
    TAKEOFF = "takeoff"
    HOLD = "hold"
    REPOSITION = "reposition"
    RETURN = "return"
    LANDING = "landing"

    @property
    def airborne(self) -> bool:
        return self in (State.TAKEOFF, State.HOLD, State.REPOSITION, State.RETURN, State.LANDING)


class Outbox:
    """File-like sink for pymavlink: MAVLink.send() writes here (and advances the sequence number)."""

    def __init__(self) -> None:
        self.chunks: list[bytes] = []

    def write(self, data: bytes) -> None:
        self.chunks.append(data)


@dataclass
class Target:
    north_m: float
    east_m: float
    up_m: float          # above launch
    speed_m_s: float


class Vehicle(asyncio.DatagramProtocol):
    def __init__(self, instance: int, launch_lat: float, launch_lon: float, profile: dict[Telemetry, float],
                 hil_socket: socket.socket) -> None:
        self.instance = instance
        self.sysid = instance + 1
        self.launch_lat, self.launch_lon = launch_lat, launch_lon
        self.profile = profile
        self.outbox = Outbox()
        self.hil_outbox = Outbox()
        self.mav = mavlink.MAVLink(self.outbox, srcSystem=self.sysid, srcComponent=mavlink.MAV_COMP_ID_AUTOPILOT1)
        self.hil_mav = mavlink.MAVLink(self.hil_outbox, srcSystem=self.sysid, srcComponent=mavlink.MAV_COMP_ID_AUTOPILOT1)
        self.hil_socket = hil_socket
        self.transport: asyncio.DatagramTransport | None = None
        self.partner: tuple[str, int] | None = None
        self.state = State.DISARMED
        self.north = self.east = self.up = 0.0           # metres from launch
        self.vn = self.ve = self.vu = 0.0
        self.target: Target | None = None
        self.next_due = {message: 0.0 for message in profile}
        self._commands = {
            mavlink.MAV_CMD_COMPONENT_ARM_DISARM: self._arm_disarm,
            mavlink.MAV_CMD_NAV_TAKEOFF: self._takeoff,
            mavlink.MAV_CMD_DO_REPOSITION: self._reposition,
            mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH: self._return_to_launch,
            mavlink.MAV_CMD_NAV_LAND: self._land,
        }
        self._encoders = {
            Telemetry.HEARTBEAT: self._heartbeat, Telemetry.GLOBAL_POSITION_INT: self._global_position,
            Telemetry.ATTITUDE: self._attitude, Telemetry.VFR_HUD: self._vfr_hud, Telemetry.SYS_STATUS: self._sys_status,
            Telemetry.EXTENDED_SYS_STATE: self._extended_sys_state, Telemetry.GPS_RAW_INT: self._gps_raw,
            Telemetry.HOME_POSITION: self._home_position,
        }
        self.next_hil = 0.0
        self.t0 = time.monotonic()

    # --- network -----------------------------------------------------------------------------
    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        if self.partner is None:
            self.partner = addr
        try:
            messages = self.mav.parse_buffer(data) or []
        except mavlink.MAVError:
            return
        for msg in messages:
            self._handle(msg)

    def flush(self) -> None:
        if self.outbox.chunks and self.partner is not None and self.transport is not None:
            self.transport.sendto(b"".join(self.outbox.chunks), self.partner)
        self.outbox.chunks.clear()

    def send(self, msg: mavlink.MAVLink_message) -> None:
        self.mav.send(msg)

    # --- commands ----------------------------------------------------------------------------
    def _handle(self, msg: mavlink.MAVLink_message) -> None:
        if isinstance(msg, mavlink.MAVLink_timesync_message) and msg.tc1 == 0:
            self.send(self.mav.timesync_encode(time.monotonic_ns(), msg.ts1))
        elif isinstance(msg, mavlink.MAVLink_command_long_message) and msg.target_system == self.sysid:
            self._command(msg.command, (msg.param1, msg.param2, msg.param3, msg.param4, msg.param5, msg.param6, msg.param7))
        elif isinstance(msg, mavlink.MAVLink_command_int_message) and msg.target_system == self.sysid:
            self._command(msg.command, (msg.param1, msg.param2, msg.param3, msg.param4, msg.x / 1e7, msg.y / 1e7, msg.z))

    def _command(self, command: int, p: tuple[float, ...]) -> None:
        handler = self._commands.get(command)
        result = handler(p) if handler is not None else mavlink.MAV_RESULT_UNSUPPORTED
        self.send(self.mav.command_ack_encode(command, result, 0, 0, 0, 0))

    def _arm_disarm(self, p: tuple[float, ...]) -> int:
        if p[0] >= 0.5 and self.state is State.DISARMED:
            self._set_state(State.ARMED, "Armed by external command")
            return mavlink.MAV_RESULT_ACCEPTED
        if p[0] < 0.5 and self.state is State.ARMED:
            self._set_state(State.DISARMED, "Disarmed by external command")
            return mavlink.MAV_RESULT_ACCEPTED
        return mavlink.MAV_RESULT_DENIED

    def _takeoff(self, p: tuple[float, ...]) -> int:
        if self.state is not State.ARMED:
            return mavlink.MAV_RESULT_DENIED
        alt = DEFAULT_TAKEOFF_ALT_M if math.isnan(p[6]) else p[6] - GROUND_ALT_M
        self.target = Target(self.north, self.east, alt, CRUISE_M_S)
        self._set_state(State.TAKEOFF, "Takeoff detected")
        return mavlink.MAV_RESULT_ACCEPTED

    def _reposition(self, p: tuple[float, ...]) -> int:
        if self.state not in (State.TAKEOFF, State.HOLD, State.REPOSITION):
            return mavlink.MAV_RESULT_DENIED
        north, east = self._local(p[4], p[5])
        up = self.up if math.isnan(p[6]) else p[6] - GROUND_ALT_M
        self.target = Target(north, east, up, p[0] if p[0] > 0 else CRUISE_M_S)
        self._set_state(State.REPOSITION)
        return mavlink.MAV_RESULT_ACCEPTED

    def _return_to_launch(self, p: tuple[float, ...]) -> int:
        if not self.state.airborne:
            return mavlink.MAV_RESULT_DENIED
        self.target = Target(0.0, 0.0, max(self.up, RTL_ALT_M), CRUISE_M_S)
        self._set_state(State.RETURN, "Returning to launch")
        return mavlink.MAV_RESULT_ACCEPTED

    def _land(self, p: tuple[float, ...]) -> int:
        if not self.state.airborne:
            return mavlink.MAV_RESULT_DENIED
        self.target = Target(self.north, self.east, 0.0, CRUISE_M_S)
        self._set_state(State.LANDING, "Landing at current position")
        return mavlink.MAV_RESULT_ACCEPTED

    def _set_state(self, state: State, text: str | None = None) -> None:
        self.state = state
        if text:
            self.send(self.mav.statustext_encode(mavlink.MAV_SEVERITY_INFO, text.encode()))
        for message in (Telemetry.HEARTBEAT, Telemetry.EXTENDED_SYS_STATE):    # report state changes at once
            if message in self.next_due:
                self.next_due[message] = 0.0

    # --- kinematics --------------------------------------------------------------------------
    def _local(self, lat: float, lon: float) -> tuple[float, float]:
        return ((lat - self.launch_lat) * METRES_PER_DEG_LAT,
                (lon - self.launch_lon) * METRES_PER_DEG_LAT * math.cos(math.radians(self.launch_lat)))

    def _latlon(self) -> tuple[float, float]:
        return (self.launch_lat + self.north / METRES_PER_DEG_LAT,
                self.launch_lon + self.east / (METRES_PER_DEG_LAT * math.cos(math.radians(self.launch_lat))))

    def step(self, dt: float) -> None:
        t = self.target
        self.vn = self.ve = self.vu = 0.0
        if t is None or not self.state.airborne:
            return
        if self.state is State.RETURN and self.up < t.up_m - ARRIVE_M:
            self._climb(t.up_m, dt)                       # climb to the return altitude first
        elif self.state is State.LANDING:
            self._climb(0.0, dt)
        else:
            dn, de = t.north_m - self.north, t.east_m - self.east
            dist = math.hypot(dn, de)
            move = min(dist, t.speed_m_s * dt)
            if dist > 0:
                self.vn, self.ve = dn / dist * move / dt, de / dist * move / dt
                self.north += dn / dist * move
                self.east += de / dist * move
            self._climb(t.up_m, dt)
            if dist - move < ARRIVE_M and abs(self.up - t.up_m) < ARRIVE_M:
                if self.state is State.RETURN:
                    self.target = Target(0.0, 0.0, 0.0, CRUISE_M_S)
                    self._set_state(State.LANDING, "RTL: land at destination")
                elif self.state in (State.TAKEOFF, State.REPOSITION):
                    self._set_state(State.HOLD)
        if self.state is State.LANDING and self.up <= 0.0:
            self.up = 0.0
            self.target = None
            self._set_state(State.DISARMED, "Disarmed by landing")

    def _climb(self, up_target: float, dt: float) -> None:
        rate = CLIMB_M_S if up_target > self.up else DESCENT_M_S
        delta = max(-rate * dt, min(rate * dt, up_target - self.up))
        self.up += delta
        self.vu = delta / dt

    # --- telemetry ---------------------------------------------------------------------------
    def emit(self, now: float) -> None:
        for message, hz in self.profile.items():
            if now >= self.next_due[message]:
                self.send(self._encoders[message]())
                self.next_due[message] = now + 1.0 / hz
        if now >= self.next_hil:
            self._send_hil_state()
            self.next_hil = now + 1.0 / HIL_STATE_HZ

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def _heading_deg(self) -> float:
        return math.degrees(math.atan2(self.ve, self.vn)) % 360.0

    def _heartbeat(self) -> mavlink.MAVLink_message:
        armed = self.state is not State.DISARMED
        base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
        status = mavlink.MAV_STATE_ACTIVE if armed else mavlink.MAV_STATE_STANDBY
        return self.mav.heartbeat_encode(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_GENERIC, base, 0, status, 3)

    def _global_position(self) -> mavlink.MAVLink_message:
        lat, lon = self._latlon()
        return self.mav.global_position_int_encode(self._boot_ms(), int(lat * 1e7), int(lon * 1e7),
                                                  int((GROUND_ALT_M + self.up) * 1000), int(self.up * 1000),
                                                  int(self.vn * 100), int(self.ve * 100), int(-self.vu * 100),
                                                  int(self._heading_deg() * 100))

    def _attitude(self) -> mavlink.MAVLink_message:
        return self.mav.attitude_encode(self._boot_ms(), 0.0, 0.0, math.radians(self._heading_deg()), 0.0, 0.0, 0.0)

    def _vfr_hud(self) -> mavlink.MAVLink_message:
        speed = math.hypot(self.vn, self.ve)
        return self.mav.vfr_hud_encode(speed, speed, int(self._heading_deg()), 50 if self.state.airborne else 0,
                                       GROUND_ALT_M + self.up, self.vu)

    def _sys_status(self) -> mavlink.MAVLink_message:
        return self.mav.sys_status_encode(0, 0, 0, 100, 16000, 500, 80, 0, 0, 0, 0, 0, 0)

    def _extended_sys_state(self) -> mavlink.MAVLink_message:
        landed = (mavlink.MAV_LANDED_STATE_IN_AIR if self.state.airborne and self.up > 0.1
                  else mavlink.MAV_LANDED_STATE_ON_GROUND)
        return self.mav.extended_sys_state_encode(mavlink.MAV_VTOL_STATE_UNDEFINED, landed)

    def _gps_raw(self) -> mavlink.MAVLink_message:
        lat, lon = self._latlon()
        return self.mav.gps_raw_int_encode(int(time.time() * 1e6), mavlink.GPS_FIX_TYPE_3D_FIX, int(lat * 1e7),
                                           int(lon * 1e7), int((GROUND_ALT_M + self.up) * 1000), 80, 120,
                                           int(math.hypot(self.vn, self.ve) * 100), int(self._heading_deg() * 100), 14)

    def _home_position(self) -> mavlink.MAVLink_message:
        return self.mav.home_position_encode(int(self.launch_lat * 1e7), int(self.launch_lon * 1e7),
                                             int(GROUND_ALT_M * 1000), 0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)

    def _send_hil_state(self) -> None:
        lat, lon = self._latlon()
        msg = self.hil_mav.hil_state_quaternion_encode(
            int(time.monotonic() * 1e6), [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0, int(lat * 1e7), int(lon * 1e7),
            int((GROUND_ALT_M + self.up) * 1000), int(self.vn * 100), int(self.ve * 100), int(-self.vu * 100), 0, 0, 0, 0, 0)
        self.hil_mav.send(msg)
        self.hil_socket.sendto(b"".join(self.hil_outbox.chunks), ("127.0.0.1", PX4_SIH_STATE_PORT_BASE + self.instance))
        self.hil_outbox.chunks.clear()


def read_launches(path: Path) -> dict[int, tuple[float, float]]:
    """sysid -> launch (lat, lon) from make_swarm.py's vehicles.tsv."""
    launches = {}
    for line in path.read_text().splitlines():
        if line.startswith("#") or not line.strip():
            continue
        sysid, _port, lat, lon, *_ = line.split("\t")
        launches[int(sysid)] = (float(lat), float(lon))
    return launches


async def run(args: argparse.Namespace) -> None:
    loop = asyncio.get_running_loop()
    launches = read_launches(args.vehicles_tsv)
    profile = PROFILES[args.profile]
    hil_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    vehicles = []
    for instance in range(args.first_instance, args.first_instance + args.count):
        lat, lon = launches[instance + 1]
        vehicle = Vehicle(instance, lat, lon, profile, hil_socket)
        await loop.create_datagram_endpoint(lambda v=vehicle: v, local_addr=("127.0.0.1", PX4_GCS_PORT_BASE + instance))
        vehicles.append(vehicle)
    print(f"{len(vehicles)} kinematic vehicles, instances {args.first_instance}..{args.first_instance + args.count - 1}, "
          f"profile {args.profile}", flush=True)
    # SIGINT is ignored in background jobs of a non-interactive shell; handle both signals explicitly.
    stop = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, stop.set)
    last = time.monotonic()
    while not stop.is_set():
        await asyncio.sleep(TICK_S)
        now = time.monotonic()
        for vehicle in vehicles:
            vehicle.step(now - last)
            vehicle.emit(now)
            vehicle.flush()
        last = now


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("vehicles_tsv", type=Path)
    ap.add_argument("--first-instance", type=int, default=0)
    ap.add_argument("--count", type=int, required=True)
    ap.add_argument("--profile", choices=sorted(PROFILES), default="lean")
    args = ap.parse_args()
    asyncio.run(run(args))
    return 0


if __name__ == "__main__":
    sys.exit(main())
