#!/usr/bin/env python3
"""Generate a wfbsim scenario for N PX4 SIH SITL vehicles sharing ground stations.

Each vehicle i (1..N) gets its own wfb-ng link (link_domain 'uav<i>', own key pair), a vehicle
station whose MAVLink service connects to PX4 instance i-1 (UDP 127.0.0.1:18570+i-1, sysid i),
and a profile on its channel's ground station that hands its MAVLink to a GCS on UDP 15000+i.
The vehicle's radio follows PX4's own position (SIH HIL_STATE_QUATERNION on UDP 19410+i-1).

Geometry, around a centre:
* Receivers: each channel's receivers on a regular polygon (one receiver: at the centre), so with
  several channels the receivers of the same vertex share a mast.
* Launch: vehicle i starts on the ground a few metres from a receiver of its channel.
* Station: vehicle i's hold point on a ring around the centre (gcs_test.py --goto flies there).
  With --snapshot-alt-m the vehicle radios are pinned at their station points at that altitude
  instead of following PX4 (a snapshot: no flight needed to measure the link there).
--backhaul sets every receiver's tower-to-station network (wfbsim CONTRACT §3.5).
The radio medium has two-ray ground reflection over flat ground, Rician fading and adjacent-channel
rejection (wfbsim CONTRACT §3.1). LDPC is used when every radio decodes it, STBC when every radio
has two chains.

Writes OUT/scenario.yaml, OUT/stations/, OUT/keys/ and OUT/vehicles.tsv (one line per vehicle for
run_swarm.sh: sysid, gcs_port, launch lat/lon, station lat/lon; a '# centre' line first). Run with the wfbsim environment's
Python (it calls wfb_keygen next to it):
  ~/wfbsim-venv/bin/python make_swarm.py OUT --vehicles 8 [--receivers 4] [--channels 165,149] [--width-mhz 10]
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

import yaml

from wfbsim.profiles import load_profiles

CENTRE_LAT, CENTRE_LON, GROUND_ALT_M = 36.530440, -83.216383, 400.0   # Sneedville, TN; flat ground
PX4_GCS_PORT_BASE = 18570          # PX4 SITL GCS link local port = 18570 + instance
PX4_SIH_STATE_PORT_BASE = 19410    # PX4 SIH sends HIL_STATE_QUATERNION to 19410 + instance
GCS_PORT_BASE = 15000              # ground station MAVLink for vehicle i goes to 15000 + i
GS_MAVLINK_SYSID = 250             # wfb-ng's injected RADIO_STATUS; default 3 would collide with vehicle 3
DEFAULT_CHANNELS = "165"
DEFAULT_RADIO = "rtl8812eu"        # BL-M8812EU2 class, both ends
GS_ANTENNA_DBI = 10.0
VEHICLE_ANTENNA_DBI = 2.0
MAST_M = 5.0                       # receiver antenna height above the ground
LAUNCH_OFFSET_M = 15.0             # launch spots on a small circle around their receiver
METRES_PER_DEG_LAT = 111320.0

# Medium (wfbsim CONTRACT §3.1)
GROUND = {"alt_m": GROUND_ALT_M, "relative_permittivity": 15.0, "polarization": "vertical", "roughness_m": 0.3}
FADING = {"k_factor_db": 10.0, "coherence_ms": 20.0}

COMMON = """[common]
wifi_channel = {channel}
wifi_region = 'US'
{agg}
[base]
ldpc = {ldpc}    # {ldpc_note}
stbc = {stbc}    # {stbc_note}
"""


def offset(north_m: float, east_m: float) -> tuple[float, float]:
    return (round(CENTRE_LAT + north_m / METRES_PER_DEG_LAT, 7),
            round(CENTRE_LON + east_m / (METRES_PER_DEG_LAT * math.cos(math.radians(CENTRE_LAT))), 7))


def polar(radius_m: float, bearing_rad: float) -> tuple[float, float]:
    """(north, east) metres from the centre."""
    return radius_m * math.cos(bearing_rad), radius_m * math.sin(bearing_rad)


def mavlink_stream(stream_rx: int, stream_tx: int, side: str, peer: str, keypair: str | None) -> str:
    entry = (f"{{'name': 'mavlink', 'stream_rx': {stream_rx:#04x}, 'stream_tx': {stream_tx:#04x}, 'service_type': 'mavlink', "
             f"'profiles': ['base', '{side}_base', 'mavlink', '{side}_mavlink'], 'peer': '{peer}'")
    return entry + (f", 'keypair': '{keypair}'}}" if keypair else "}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out", type=Path)
    ap.add_argument("--vehicles", type=int, required=True)
    ap.add_argument("--receivers", type=int, default=1, help="receivers per channel, on a regular polygon")
    ap.add_argument("--receiver-radius-m", type=float, default=1500.0, help="polygon radius (ignored for one receiver)")
    ap.add_argument("--channels", default=DEFAULT_CHANNELS, help="comma-separated; one ground station per channel")
    ap.add_argument("--radius-m", type=float, default=2000.0, help="ring of the vehicles' station (hold) points")
    ap.add_argument("--agg", type=float, help="mavlink_agg_timeout [s] on all stations (wfb-ng default 0.1)")
    ap.add_argument("--gs-radio", default=DEFAULT_RADIO, help="wfbsim radio profile of the receivers")
    ap.add_argument("--vehicle-radio", default=DEFAULT_RADIO, help="wfbsim radio profile of the vehicles")
    ap.add_argument("--width-mhz", type=int, default=20, help="channel width of every node")
    ap.add_argument("--snapshot-alt-m", type=float, help="pin vehicle radios at their station points, this high above ground")
    ap.add_argument("--backhaul", default="lan", help="receivers' backhaul preset: lan, cable, 5g, lte, starlink")
    args = ap.parse_args()

    out = args.out
    (out / "stations").mkdir(parents=True, exist_ok=False)
    keygen = Path(sys.executable).parent / "wfb_keygen"
    agg = f"mavlink_agg_timeout = {args.agg}\n" if args.agg is not None else ""
    channels = [int(c) for c in args.channels.split(",")]
    profiles = load_profiles(None, "built-in")
    ldpc_ok = profiles[args.gs_radio].ldpc_rx and profiles[args.vehicle_radio].ldpc_rx
    # A one-chain radio cannot transmit STBC; rx_chains stands in for transmit chains here.
    stbc_ok = min(profiles[args.gs_radio].rx_chains, profiles[args.vehicle_radio].rx_chains) >= 2
    fmt = {"agg": agg, "ldpc": int(ldpc_ok), "stbc": int(stbc_ok),
           "ldpc_note": "every radio here decodes LDPC" if ldpc_ok else "a radio here cannot decode LDPC",
           "stbc_note": "every radio here has two chains" if stbc_ok else "a one-chain radio here cannot transmit STBC"}

    def receiver_ne(k: int) -> tuple[float, float]:
        if args.receivers == 1:
            return 0.0, 0.0
        return polar(args.receiver_radius_m, 2 * math.pi * k / args.receivers)

    nodes, stations, vehicle_lines = [], [], []
    groups = {ch: {"receivers": [], "profiles": [], "keys": {}, "sections": []} for ch in channels}
    for ch in channels:
        for k in range(args.receivers):
            name = f"rx{ch}_{k + 1}"
            groups[ch]["receivers"].append(name)
            lat, lon = offset(*receiver_ne(k))
            nodes.append({"name": name, "radio": args.gs_radio, "channel": ch, "width_mhz": args.width_mhz,
                          "antenna": {"gain_dbi": GS_ANTENNA_DBI}, "tx": True, "backhaul": {"preset": args.backhaul},
                          "position": {"static": {"lat": lat, "lon": lon, "alt_m": GROUND_ALT_M + MAST_M}}})

    for i in range(1, args.vehicles + 1):
        ch = channels[(i - 1) % len(channels)]
        common = COMMON.format(channel=ch, **fmt)
        key_dir = out / "keys" / f"uav{i}"
        key_dir.mkdir(parents=True)
        subprocess.run([str(keygen)], cwd=key_dir, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        rx_n, rx_e = receiver_ne(((i - 1) // len(channels)) % args.receivers)
        l_n, l_e = polar(LAUNCH_OFFSET_M, 2 * math.pi * (i - 1) / args.vehicles)
        launch = offset(rx_n + l_n, rx_e + l_e)
        station = offset(*polar(args.radius_m, 2 * math.pi * (i - 1) / args.vehicles))
        vehicle_lines.append(f"{i}\t{GCS_PORT_BASE + i}\t{launch[0]}\t{launch[1]}\t{station[0]}\t{station[1]}")
        nodes.append({"name": f"uav{i}_radio", "radio": args.vehicle_radio, "channel": ch, "width_mhz": args.width_mhz,
                      "antenna": {"gain_dbi": VEHICLE_ANTENNA_DBI},
                      "position": ({"static": {"lat": station[0], "lon": station[1], "alt_m": GROUND_ALT_M + args.snapshot_alt_m}}
                                   if args.snapshot_alt_m is not None else {"px4_sih": {"port": PX4_SIH_STATE_PORT_BASE + i - 1}})})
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
            f"{COMMON.format(channel=ch, **fmt)}\n[mavlink]\nmavlink_sys_id = {GS_MAVLINK_SYSID}\n\n" + "\n".join(grp["sections"]))
        stations.append({"name": f"gs_ch{ch}", "config": cfg, "profiles": grp["profiles"], "nodes": grp["receivers"], "keys": grp["keys"]})

    scenario = {"seed": 1, "report_interval_s": 10,
                "medium": {"rssi_jitter_db": 0.0, "queue_frames": 64, "ground": GROUND, "fading": FADING},
                "nodes": nodes, "stations": stations}
    (out / "scenario.yaml").write_text(
        f"# {args.vehicles} PX4 SIH vehicles, channels {args.channels} at {args.width_mhz} MHz, "
        f"{args.receivers} {args.gs_radio} receiver(s) per channel (polygon radius {args.receiver_radius_m:.0f} m), "
        f"{args.vehicle_radio} vehicles, stations on a {args.radius_m:.0f} m ring"
        + (f" (snapshot: radios pinned there at {args.snapshot_alt_m:.0f} m)" if args.snapshot_alt_m is not None else "")
        + f", backhaul {args.backhaul}, LDPC {int(ldpc_ok)}, STBC {int(stbc_ok)}. "
        f"Generated by make_swarm.py.\n" + yaml.safe_dump(scenario, sort_keys=False))
    (out / "vehicles.tsv").write_text(f"# centre\t{CENTRE_LAT}\t{CENTRE_LON}\n" + "\n".join(vehicle_lines) + "\n")
    print(f"{out}: {args.vehicles} vehicles, channels {args.channels}, {args.receivers} receiver(s) per channel, "
          f"GCS ports {GCS_PORT_BASE + 1}..{GCS_PORT_BASE + args.vehicles}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
