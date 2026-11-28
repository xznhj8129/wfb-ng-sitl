# wfbsim

**Run real wfb-ng without any radios.** wfbsim stands in for every Wi-Fi card in a wfb-ng setup
— the ground receivers, the vehicles' radios — and decides, frame by frame, who hears whom and how
well. Everything else is the real thing: the real `wfb-server`, real FEC and encryption, real
multi-receiver diversity and uplink node selection, and whatever you feed into or read out of the
wfb streams: video, MAVLink, your own UDP data.

## Why

Testing a wfb-ng system normally means radios, a field and a lot of walking. Testing several
vehicles, spread-out ground receivers or a channel plan means a lot more of all three. wfbsim moves
that onto one computer: you can fly SITL vehicles (PX4, INAV) through MPFC, watch their video and
telemetry go through wfb-ng exactly as configured, and see what happens when they fly out of range,
crowd one channel, hand over between ground receivers, or when a setting is wrong (for example a
vehicle sending LDPC to a receiver that cannot decode it). No root, no hardware, repeatable.

## How it works

wfb-ng already supports *distributed operation*: a central `wfb-server` talks to remote radio
nodes over plain UDP. wfbsim pretends to be all of those nodes at once:

```text
  vehicle wfb-server ──UDP──┐                         ┌──UDP── ground wfb-server
  (real, cluster mode)      │   ┌─────────────────┐   │       (real, cluster mode)
                            └──►│ wfbsim:         │◄──┘
                                │ simulated radios│
  MPFC / SITL positions ──────► │ + radio medium  │
                                └─────────────────┘
```

Each station is an unmodified `wfb-server` running your own wfb-ng config; wfbsim only appends the
cluster, path and port settings it needs. When a station transmits, wfbsim works out, from the
radios' positions, channels and capabilities, who receives the frame, how strong it arrives on each
antenna, whether it collides, and hands it on in exactly the format a real receiver node would.

The radio model is deliberately simple but grounded: free-space path loss, or optionally a ground
reflection over flat ground; optional fading; antenna gain and beamwidth (a ground dish or sector,
fixed or kept on a vehicle by a tracker); receiver sensitivity per data rate, with the LDPC coding
gain; noise, interference and leakage from neighbouring channels; real 802.11 frame timing and Wi-Fi
channel access (carrier sense, random backoff, collisions, hidden nodes, half-duplex radios). Channel
capacity and collision rates are checked against theory with `wfbsim calibrate`. Every path is line of
sight over flat ground: it does not model terrain or the curve of the earth, external interference or
driver quirks — those still need real radios.

The full behaviour is specified in [CONTRACT.md](CONTRACT.md).

## What you need

* Linux with Python 3.11 or newer, a C/C++ compiler, and the libpcap and libsodium development
  headers (`libpcap-dev`, `libsodium-dev`).
* For MPFC positions: an MQTT broker (e.g. Mosquitto) that your MPFC instances publish to.
* wfb-ng's IP tunnel needs the `CAP_NET_ADMIN` capability; the examples use plain UDP streams
  instead, so they run as an ordinary user.

## Getting started

Build the environment once. It compiles wfb-ng 26.11 and installs it, together with wfbsim, into
`wfbsim/.venv` — nothing is installed system-wide:

```bash
./scripts/setup-env.sh
```

If the checkout is shared with another machine that has a different Python version, give each
machine its own environment: `WFBSIM_VENV=~/wfbsim-venv ./scripts/setup-env.sh`, then run
`~/wfbsim-venv/bin/wfbsim`.

Create the key pair for the bench example and run it for a minute:

```bash
.venv/bin/wfbsim keygen examples/bench/keys
.venv/bin/wfbsim run examples/bench/scenario.yaml --duration 60
```

The bench example is one ground station with one receiver and one vehicle 10 m away. While it
runs, the vehicle's video input is `127.0.0.1:5602` and the ground station's video output is UDP
`127.0.0.1:5600`, exactly as on real hardware; for example stream a camera into the vehicle side
and play the ground side with GStreamer or QGroundControl. The data stream is a two-way UDP link
between `127.0.0.1:7001` (ground) and `127.0.0.1:7101` (vehicle).

`wfbsim plan SCENARIO` prepares everything without starting anything and prints which simulated
address and ports each radio and station received.

## Examples

| Scenario | What it shows |
|---|---|
| `examples/bench` | One receiver, one vehicle at 10 m: video, MAVLink and a two-way data stream |
| `examples/range` | The vehicle flies away to 9 km; watch FEC work harder and then the link fade |
| `examples/two_rockets` | Two ground receivers 6 km apart; continuous video through diversity and an uplink handover |
| `examples/dish` | A tracking receive-only dish and an omni for the uplink on one mast, while the vehicle flies out to 60 km |
| `examples/swarm4` | Four vehicles on one channel, each with its own link, key and ports on one ground station |
| `examples/mpfc` | The vehicle's radio follows an MPFC instance's position (MPFC + PX4/INAV SITL) |
| `examples/px4_sih` | PX4 SIH SITL flown over the link by a command-line test GCS (`gcs_test.py`, needs pymavlink): link quality, then arm, take off, hover, land |
| `examples/px4_swarm` | N PX4 SIH vehicles at once (`make_swarm.py` writes the scenario: one link and key per vehicle, receivers on a polygon, channels, channel width, radio types, ground reflection and fading, radios following PX4's position; `run_swarm.sh` launches trimmed PX4 instances and/or lightweight point-mass MAVLink vehicles (`kinematic_vehicles.py`), optionally switches PX4's MAVLink to `low_bandwidth`, and either flies every vehicle to its station and back or takes a snapshot: radios pinned at their stations, link and command round trips measured without flying) |

`range`, `two_rockets`, `dish` and `mpfc` reuse the bench station configs and keys; `px4_sih` reuses the bench keys. `swarm4` needs one key
pair per vehicle: `for n in 1 2 3 4; do .venv/bin/wfbsim keygen examples/swarm4/keys/uav$n; done`.

## Writing a scenario

A scenario file lists the **nodes** (simulated radios) and the **stations** (wfb-server instances):

```yaml
nodes:
  - name: rocket1
    radio: ar9280_rocket_m5          # built-in profiles: ar9280_rocket_m5, rtl8812eu, rtl8812au, ar9271
    channel: 165
    antenna: {gain_dbi: 10}
    position: {static: {lat: 36.530440, lon: -83.216383, alt_m: 400}}
  - name: uav1_radio
    radio: rtl8812eu
    channel: 165
    antenna: {gain_dbi: 2}
    position:
      mpfc: {topic: mpfc/uav1/uav_controller/UAV/STATE/UAV.State.Navigation.Position}

stations:
  - name: gs
    config: stations/gs.cfg           # your wfb-ng config, unchanged
    profiles: [gs_sim]                # profiles to run
    nodes: [rocket1]                  # this station's radios
    keys: {gs.key: keys/gs.key}       # key files, under the names the config uses
```

A node's position is `static`, a timed `waypoints` track, `mpfc` (follow an MPFC bus) or `px4_sih`
(follow a PX4 SIH SITL instance's own simulated position). An
antenna with only `gain_dbi` radiates equally in every direction. Give it beamwidths and it becomes
directional, pointed at a fixed azimuth and elevation or kept on another node by an ideal tracker:

```yaml
    antenna:
      gain_dbi: 30
      beamwidth_deg: {horizontal: 5, vertical: 5}
      pointing: {track: uav1_radio}          # or {azimuth_deg: 120, elevation_deg: 2}
```

Optional settings — transmit power, channel width, receive-only nodes, ground reflection, fading,
adjacent-channel rejection, extra path loss, shadowing, queue length, your own radio profiles — are
described in [CONTRACT.md](CONTRACT.md) and shown in the
examples. The built-in radio figures are typical values, not measurements: calibrate them against a
real range test before trusting absolute distances.

All stations share one computer, so the ports your configs use for applications (video, MAVLink,
UDP data) must not clash between stations.

## What you get out

* Your applications' own view: video and data on the ports your configs define.
* The stations' own wfb-ng statistics (`wfb-cli`, or the JSON API on the ports `plan` prints),
  showing the simulated signal strength, FEC repairs and losses.
* `runs/<scenario>-<time>/`: each station's log and generated config, and `stats.jsonl` with what
  every simulated radio sent, received and lost (and why), and how busy each channel was.
