#!/usr/bin/env python3
"""Generate a wfbsim scenario for N PX4 SITL vehicles sharing one ground station.

Each vehicle i (1..N) gets its own wfb-ng link (link_domain 'uav<i>', own key pair), a vehicle
station whose MAVLink service connects to PX4 instance i-1 (UDP 127.0.0.1:18570+i-1, sysid i),
and a profile on the ground station that hands its MAVLink to a GCS on UDP GCS_PORT_BASE+i.
Vehicles sit on a ring around the first receiver; receivers are spread on a line.
With --channels, vehicles are split round-robin over the channels and each channel gets its own
ground station (one wfb-server) with --receivers receivers on that channel.

Run with the wfbsim environment's Python (it calls wfb_keygen next to it):
  ~/wfbsim-venv/bin/python make_swarm.py OUT_DIR --vehicles 8 [--receivers 1] [--channels 165,149] [--radius-m 2000]
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

import yaml

HOME_LAT, HOME_LON, HOME_ALT_M = 36.530440, -83.216383, 400.0   # Sneedville, TN
PX4_GCS_PORT_BASE = 18570          # PX4 SITL GCS link local port = 18570 + instance
GCS_PORT_BASE = 15000              # ground station MAVLink for vehicle i goes to 15000 + i
GS_MAVLINK_SYSID = 250             # wfb-ng's injected RADIO_STATUS; default 3 would collide with vehicle 3
DEFAULT_CHANNELS = "165"
METRES_PER_DEG_LAT = 111320.0

COMMON = """[common]
wifi_channel = {channel}
wifi_region = 'US'
{agg}
[base]
ldpc = 0    # Rocket M5 (AR9280) cannot decode LDPC
stbc = 1
"""


def offset(north_m: float, east_m: float) -> dict:
    return {"lat": round(HOME_LAT + north_m / METRES_PER_DEG_LAT, 7),
            "lon": round(HOME_LON + east_m / (METRES_PER_DEG_LAT * math.cos(math.radians(HOME_LAT))), 7)}


def mavlink_stream(stream_rx: int, stream_tx: int, side: str, peer: str, keypair: str | None) -> str:
    entry = (f"{{'name': 'mavlink', 'stream_rx': {stream_rx:#04x}, 'stream_tx': {stream_tx:#04x}, 'service_type': 'mavlink', "
             f"'profiles': ['base', '{side}_base', 'mavlink', '{side}_mavlink'], 'peer': '{peer}'")
    return entry + (f", 'keypair': '{keypair}'}}" if keypair else "}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out", type=Path)
    ap.add_argument("--vehicles", type=int, required=True)
    ap.add_argument("--receivers", type=int, default=1, help="receivers per channel")
    ap.add_argument("--channels", default=DEFAULT_CHANNELS, help="comma-separated; one ground station per channel")
    ap.add_argument("--receiver-spacing-m", type=float, default=3000.0)
    ap.add_argument("--radius-m", type=float, default=2000.0, help="ring radius of the vehicles around the first receiver")
    ap.add_argument("--vehicle-alt-m", type=float, default=50.0, help="vehicle radios above the receivers")
    ap.add_argument("--agg", type=float, help="mavlink_agg_timeout [s] on all stations (wfb-ng default 0.1)")
    args = ap.parse_args()

    out = args.out
    (out / "stations").mkdir(parents=True, exist_ok=False)
    keygen = Path(sys.executable).parent / "wfb_keygen"
    agg = f"mavlink_agg_timeout = {args.agg}\n" if args.agg is not None else ""
    channels = [int(c) for c in args.channels.split(",")]

    nodes, stations = [], []
    groups = {ch: {"receivers": [], "profiles": [], "keys": {}, "sections": []} for ch in channels}
    for g, ch in enumerate(channels):
        for k in range(args.receivers):
            name = f"rx{ch}_{k + 1}"
            groups[ch]["receivers"].append(name)
            nodes.append({"name": name, "radio": "ar9280_rocket_m5", "channel": ch, "antenna": {"gain_dbi": 10},
                          "tx": True, "position": {"static": {**offset(0.0, k * args.receiver_spacing_m), "alt_m": HOME_ALT_M}}})

    for i in range(1, args.vehicles + 1):
        ch = channels[(i - 1) % len(channels)]
        common = COMMON.format(channel=ch, agg=agg)
        key_dir = out / "keys" / f"uav{i}"
        key_dir.mkdir(parents=True)
        subprocess.run([str(keygen)], cwd=key_dir, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        bearing = 2 * math.pi * (i - 1) / args.vehicles
        nodes.append({"name": f"uav{i}_radio", "radio": "rtl8812eu", "channel": ch, "antenna": {"gain_dbi": 2},
                      "position": {"static": {**offset(args.radius_m * math.cos(bearing), args.radius_m * math.sin(bearing)),
                                              "alt_m": HOME_ALT_M + args.vehicle_alt_m}}})
        (out / "stations" / f"uav{i}.cfg").write_text(
            f"# Vehicle {i}: MAVLink to PX4 instance {i - 1} (sysid {i}), link_domain 'uav{i}', channel {ch}.\n\n{common}\n"
            f"[drone_px4]\nstreams = [{mavlink_stream(0x90, 0x10, 'drone', f'connect://127.0.0.1:{PX4_GCS_PORT_BASE + i - 1}', None)}]\n"
            f"link_domain = 'uav{i}'\n")
        stations.append({"name": f"uav{i}", "config": f"stations/uav{i}.cfg", "profiles": ["drone_px4"],
                         "nodes": [f"uav{i}_radio"], "keys": {"drone.key": f"keys/uav{i}/drone.key"}})
        grp = groups[ch]
        grp["profiles"].append(f"gs_uav{i}")
        grp["keys"][f"gs_uav{i}.key"] = f"keys/uav{i}/gs.key"
        grp["sections"].append(f"[gs_uav{i}]\nstreams = [{mavlink_stream(0x10, 0x90, 'gs', f'connect://127.0.0.1:{GCS_PORT_BASE + i}', f'gs_uav{i}.key')}]\n"
                               f"link_domain = 'uav{i}'\n")

    # Ground stations go last: their API ports (one pair per profile) then cannot overlap a later station's.
    for ch, grp in groups.items():
        cfg = f"stations/gs_ch{ch}.cfg"
        (out / cfg).write_text(
            f"# Ground station for channel {ch}: one MAVLink profile per vehicle; vehicle i's MAVLink goes to UDP {GCS_PORT_BASE}+i.\n\n"
            f"{COMMON.format(channel=ch, agg=agg)}\n[mavlink]\nmavlink_sys_id = {GS_MAVLINK_SYSID}\n\n" + "\n".join(grp["sections"]))
        stations.append({"name": f"gs_ch{ch}", "config": cfg, "profiles": grp["profiles"], "nodes": grp["receivers"], "keys": grp["keys"]})

    scenario = {"seed": 1, "report_interval_s": 10, "medium": {"rssi_jitter_db": 1.0, "queue_frames": 64},
                "nodes": nodes, "stations": stations}
    (out / "scenario.yaml").write_text(
        f"# {args.vehicles} PX4 SITL vehicles, channels {args.channels}, {args.receivers} receiver(s) per channel, ring radius {args.radius_m:.0f} m. "
        f"Generated by make_swarm.py.\n" + yaml.safe_dump(scenario, sort_keys=False))
    print(f"{out}: {args.vehicles} vehicles, channels {args.channels}, {args.receivers} receiver(s) per channel, "
          f"GCS ports {GCS_PORT_BASE + 1}..{GCS_PORT_BASE + args.vehicles}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
