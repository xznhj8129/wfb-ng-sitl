# wfbsim contract

wfbsim lets real, unmodified wfb-ng run without radios. It impersonates every radio
("cluster node") in a scenario and decides, frame by frame, which radios receive what and with
which signal strength. Everything above the radio — `wfb-server`, `wfb_tx`, `wfb_rx`, FEC,
encryption, diversity combining, TX-node selection, and whatever applications feed or consume
the wfb streams — runs for real.

This document is the contract the implementation follows. It is derived from wfb-ng 26.11
(tag `wfb-ng-26.11`, commit `5ebc492`); the cited structures are from that source.

## 1. Roles

| Role | What it is | Owned by |
|---|---|---|
| **Station** | One real `wfb-server` process running the user's wfb-ng config in `--cluster manual` mode, e.g. a ground station or one vehicle | wfb-ng (launched and supervised by wfbsim) |
| **Node** | One simulated radio: a position, a channel, a radio profile, transmit settings. Each node belongs to exactly one station and appears to that station as a wfb-ng cluster node with one wlan | wfbsim |
| **Medium** | The shared radio channel model: who can sense, hear and decode whom, airtime, contention | wfbsim |
| **Position source** | Where a node is: fixed, a scripted track, or live from an MPFC bus | wfbsim |
| **Scenario** | The YAML file declaring nodes, stations and medium parameters | user |

A vehicle normally deploys wfb-ng standalone (`--wlans`); in simulation every station runs in
cluster mode with its own simulated node(s). Profiles and streams are the user's real ones; only
the cluster, path and port settings are overlaid (§4).

## 2. Wire interfaces (wfb-ng cluster protocol)

wfbsim speaks exactly the two UDP datagram formats a real cluster node speaks. It never decrypts,
re-encrypts or rewrites wfb payloads; payloads are opaque bytes.

### 2.1 Station → node: injection datagram

Sent by a station's distributed transmitter (`wfb_tx -d`, `RemoteTransmitter::inject_packet`) to
`node_ip : tx_port_base + wlan_idx`:

| Bytes | Field |
|---|---|
| 4 | fwmark, network order (0 when qdisc is unused) |
| variable | radiotap header as built by `init_radiotap_header` (HT: TX_FLAGS + MCS; VHT: TX_FLAGS + VHT). Length in bytes 2–3, little endian |
| 24 | IEEE 802.11 header (`ieee80211_header`); bytes 12–15 (source MAC tail) carry `channel_id` big endian |
| rest | wfb packet (session or data packet), opaque |

`channel_id = (link_id << 8) | radio_port`. From the radiotap header wfbsim reads the PHY mode
(HT/VHT), MCS index, spatial streams, bandwidth, short GI, STBC and LDPC. Any radiotap field wfbsim
does not understand is a hard error: wfb-ng only emits the two templates above.

### 2.2 Node → station: forwarder datagram

Sent to the station aggregator `server_address : port` of the matching stream (`wfb_rx -a`), with
the node's IP as source address (the aggregator derives antenna identities from it):

| Bytes | Field (`wrxfwd_t`, packed) |
|---|---|
| 1 | `wlan_idx` — always 0 (one wlan per node) |
| 4 | `antenna[RX_ANT_MAX=4]` — antenna index per receive chain, `0xff` unused |
| 4 | `rssi[4]` — dBm per receive chain (int8), `-128` unused |
| 4 | `noise[4]` — dBm noise per receive chain (int8), `127` unused |
| 2 | `freq` — MHz, network order |
| 1 | `mcs_index` |
| 1 | `bandwidth` — MHz |
| rest | the wfb packet, without radiotap and 802.11 header |

wfbsim does not emit `WFB_PACKET_DEDUP_STATS`; a node has one wlan, so there is nothing to
deduplicate locally (the aggregator deduplicates across nodes itself).

### 2.3 Routing rule

A transmission carrying `channel_id (L, P)` that a node decodes is forwarded, once per binding,
to every binding of that node whose `link_id == L` and `stream_rx == P`. This is exactly the
filter of the `wfb_rx -f -p P -i L` forwarders a real node would run.

### 2.4 Bindings come from wfb-ng, never re-derived

For each station, wfbsim runs wfb-ng's own `wfb_ng.cluster.parse_cluster_services(profiles)`, with
the profiles sorted as `wfb-server` sorts its `--profiles` before allocating ports,
against the station's effective config (subprocess `python -m wfbsim.station_map`) and uses the
result as the single source of truth for: node IPs, per service `link_id`, `stream_rx`,
`stream_tx`, `tx_port_base`, wlans, and the aggregator address/port (`rx_fwd`). Port allocation is
order-dependent inside wfb-ng (every service consumes node ports, with or without TX), so it is
never recomputed by wfbsim.

## 3. Medium model

Deliberately simple, deterministic for a given seed, checked against 802.11 DCF theory
(`wfbsim calibrate`) and compared with bench measurements of real hardware (Rocket M5 ground
receiver, Pi Zero 2W + BL-M8812EU2 vehicle). Time is a discrete-event clock running in real time:
every decision uses event timestamps, events execute in timestamp order, and real wfb-ng processes see
datagrams at the corresponding wall-clock moments (scheduler jitter ≈ 1 ms).

### 3.1 Signal

For transmitter *t* and receiver *r*:

```
P_rx = P_tx(t) + G_t(→r) + G_r(→t) − PL(t, r) − L_extra − S(t,r)
FSPL = 20·log10(d_m) + 20·log10(f_MHz) − 27.55      (d clamped to ≥ 1 m)
```

* `d` is the 3-D distance between the node positions at evaluation time.
* `PL` is `FSPL` without `medium.ground`. With it, `PL` is the two-ray model over a flat ground plane
  at `ground.alt_m` (no terrain, no earth curvature): antenna heights `h = max(alt − ground.alt_m, 0.1 m)`,
  horizontal separation `D = sqrt(d² − (h_t − h_r)²)`, reflected path `d_r = sqrt(D² + (h_t + h_r)²)`,
  grazing angle `ψ = atan((h_t + h_r) / D)`, and
  `PL = FSPL(d) − 20·log10(max(|1 + ρ·Γ(ψ)·(d / d_r)·e^(−j·2π(d_r − d)/λ)|, 10⁻³))`.
  `Γ` is the Fresnel reflection coefficient of a lossless ground with relative permittivity `ε`
  (`ground.relative_permittivity`) for the antennas' polarization (`ground.polarization`):
  vertical `(ε·sinψ − √(ε − cos²ψ)) / (ε·sinψ + √(ε − cos²ψ))`, horizontal
  `(sinψ − √(ε − cos²ψ)) / (sinψ + √(ε − cos²ψ))`. `ρ = exp(−8·(π·σ_h·sinψ / λ)²)` is the Ament
  roughness factor for a surface height spread `σ_h` (`ground.roughness_m`). Both rays use the antenna
  gains toward the direct path.
* `G_x(→y)` is node x's antenna gain in the direction of node y. An antenna without beamwidths is
  isotropic: its peak gain in every direction. With beamwidths, the direction is taken as azimuth
  (clockwise from true north) and elevation (above the local horizontal) in x's local
  east-north-up frame, and the pattern is that of 3GPP TR 38.901 Table 7.3-1 with the antenna's own
  figures: `A_h = min(12·(Δaz / BW_h)², A_max)`, `A_v = min(12·(Δel / BW_v)², A_max)`,
  `G = G_peak − min(A_h + A_v, A_max)`. `BW` is the full half-power beamwidth (3 dB down at
  `Δ = BW/2`), `Δaz` and `Δel` are the offsets from the boresight, `A_max` the floor (default
  30 dB). A plane without a beamwidth contributes nothing (omnidirectional in azimuth, or no
  elevation pattern).
* The boresight is fixed (azimuth, elevation) or kept by an ideal tracker on another node's current
  position (no slew rate, no lag). A tracker whose target has no fix holds its last pointing.
* `L_extra` is a scenario-wide extra path loss (dB), default 0.
* `S(t,r)` is optional static log-normal shadowing per node pair (σ from the scenario, default 0),
  drawn once per pair from the scenario seed.
* Per receive chain the reported RSSI is `P_rx + F_i + N(0, rssi_jitter_db)`, the jitter drawn per frame.
  `F_i` is 0 dB without `medium.fading`. With it, `F_i = 10·log10|h_i|²` is Rician small-scale fading,
  independent per (transmitter, receiver, chain): `h = √(K/(K+1)) + √(1/(K+1))·g`, `K` from
  `fading.k_factor_db`, `g` a unit complex Gaussian that evolves between evaluations of that link as
  `g ← ρ·g + √(1 − ρ²)·w` with `ρ = exp(−Δt / fading.coherence_ms)` (mean power gain 1).
* Noise per chain is the profile noise floor + 10·log10(bandwidth/20 MHz).
* Carrier sense (§3.3) uses `P_rx` without fading, on the node's own channel only.

A transmission on another channel reaches a receiver attenuated by the adjacent-channel rejection
`ACR`: with the centre-frequency separation `Δf` and `B = (w_t + w_r) / 2`, `ACR = 0` when
`Δf < B` (the spectra overlap), `adjacent_db` when `B ≤ Δf < 2B`, `alternate_db` when
`2B ≤ Δf < 3B`, `beyond_db` otherwise (defaults 16 / 32 / 50 dB; 16 and 32 dB are the 802.11 OFDM
minimum adjacent and alternate channel rejection). It only interferes; it is never decoded.

### 3.2 Reception

A transmission is evaluated for each receiver at its end time:

1. **Half duplex:** a receiver whose own transmission overlaps it in time receives nothing.
2. **Decodability:** the receiver's profile must support the frame's PHY: LDPC, VHT, bandwidth,
   MCS and spatial streams (e.g. an AR9280 cannot decode LDPC or VHT). Otherwise: undecodable.
3. **SINR:** per chain `SNR_i = RSSI_i − N`; chains combine by maximal-ratio (linear sum).
   Interference is the sum of the mean received power (no fading) of every other transmission
   overlapping it in time at that receiver, on any channel, each reduced by its `ACR`, added to the
   noise.
4. **Packet error:** with `req` = the profile's sensitivity for that MCS minus its noise floor
   (sensitivity defined as 10 % PER at `sensitivity_ref_bytes`), lowered by the profile's
   `ldpc_gain_db` when the frame uses LDPC, a logistic waterfall of width `w`
   whose position depends on the frame length:
   `p_req = 1 − 0.9^(bytes / sensitivity_ref_bytes)` (the PER at `req` under independent bit
   errors), `PER = 1 / (1 + exp((SINR − req) / w + ln((1 − p_req) / p_req)))`. Length moves the curve
   (shorter frames gain a fraction of a dB) but does not flatten its tail, so no frame decodes far
   below its MCS's sensitivity; every MCS's curve lies at or above MCS 0's, so a frame too weak to
   detect is lost. One draw decides.
   A loss is attributed to **collision** when the same frame would have succeeded without
   interference, otherwise to **signal**.

STBC transmit diversity gain is not modelled.

### 3.3 Airtime and access (CSMA/CA, per node)

* Frame duration: HT/VHT mixed-format preamble (20 µs legacy + 8 µs HT-SIG/VHT-SIG-A
  + 4 µs STF + 4 µs per LTF; STBC doubles the single-stream LTF count) plus
  `ceil((16 + 8·bytes + 6) / N_DBPS)` OFDM symbols of 4 µs (3.6 µs with short GI). `bytes` counts
  the 802.11 header, wfb packet and 4-byte FCS. `N_DBPS` is from the 802.11 HT/VHT rate tables.
* Access: a node with a queued frame waits until it senses the channel idle, then DIFS (34 µs)
  plus a uniform backoff of 0..15 slots (9 µs). It senses another transmission when that
  transmission's received power at the node is at least the node radio's MCS 0 sensitivity
  (a preamble it could decode it can detect), or at least `carrier_sense_dbm` when the scenario sets
  it for all radios (−82 dBm is the 802.11 minimum preamble-detect requirement, which yields more
  hidden nodes). A transmission that starts during the backoff freezes it, keeping the slots not
  yet counted down (only completed idle slots count); it resumes after that transmission ends. Two
  nodes reaching zero in the same slot transmit together and collide. Nodes that cannot sense each
  other (hidden nodes) overlap freely. `wfbsim calibrate` checks this model against Bianchi's
  fixed-window collision probability.
* No ACKs, no retries (wfb-ng injects with `NOACK`).
* Each node has a FIFO transmit queue of `queue_frames` frames; a frame arriving at a full queue
  is dropped (counted). Overload therefore shows as delay first, then loss.

Calibration check: one 1460-byte HT20 MCS1 frame with STBC takes ≈ 0.94 ms + ≈ 0.10 ms mean
access overhead ≈ 1.04 ms, i.e. ≈ 960 frames/s for a saturated channel; the bench measured ≈ 975.

### 3.4 Unknown position

A node whose position source has no current fix neither transmits (frames dropped, counted) nor
receives. A tracking antenna whose target has never had a fix has no pointing: until then its node's
links are evaluated as unknown position (nothing it sends is received, it receives nothing).

### 3.5 Backhaul

Each node reaches its station over a backhaul: the network between a tower and the ground station.
Both directions cross it: datagrams the station sends the node to transmit, and datagrams the node
forwards to the station's aggregators. Each datagram is delayed by `latency + jitter·|N(0, 1)|`
(independently, so jitter can reorder) or lost with probability `loss`. A node sets
`backhaul: {preset: <name>}` or `backhaul: {latency_ms, jitter_ms, loss}`; the default is `lan`.
Presets (one-way, rough typical figures to calibrate, like the radio profiles):

| Preset | latency | jitter | loss |
|---|---|---|---|
| `lan` | 0.2 ms | 0.1 ms | 0 |
| `cable` | 10 ms | 3 ms | 0.1 % |
| `5g` | 12 ms | 5 ms | 0.2 % |
| `lte` | 35 ms | 15 ms | 0.5 % |
| `starlink` | 30 ms | 10 ms | 1 % |

## 4. Stations

For each station wfbsim creates `<run_dir>/stations/<name>/` containing:

* `station.cfg` — the user's config file **unchanged**, followed by a generated overlay
  (wfb-ng parses with `RawConfigParser(strict=False)`; later keys win):
  * `[path]`: `conf_dir` = the station's key directory, `bin_dir` = the directory of the wfb-ng
    binaries in wfbsim's environment, `tmp_dir`/`log_dir` = the station directory.
  * `[cluster]`: `nodes` = this station's simulated nodes (`{node_ip: {'wlans': ['sim0'],
    'wifi_txpower': None | 'off'}}`, `'off'` for receive-only nodes), `server_address =
    '127.0.0.1'`, a station-unique `base_port_server`, the common `base_port_node`.
  * every launched profile: station-unique `stats_port` and `api_port`.
* `conf/` — the key files named in the scenario, copied in under the names the config uses.
* `server.log` — the station's output.

Node IPs are allocated from `127.0.1.0/24` in scenario order; Linux routes all of `127/8` to
loopback, so every node has its own address and all nodes share the same node port numbers.

All stations share one network namespace: application-facing ports in the users' configs (video,
MAVLink, UDP peers) must be distinct, as on any single host. wfb-ng's IP tunnel needs
`CAP_NET_ADMIN`; tunnel streams work only when wfbsim runs with it.

## 5. Lifecycle

1. Load and validate the scenario (unknown keys, missing required keys, unknown radio profiles,
   nodes without exactly one station are errors).
2. Allocate node IPs and ports, write station directories.
3. Compute each station's bindings with wfb-ng (§2.4).
4. Bind every node's transmit sockets, start position sources and the medium.
5. Start every station's `wfb-server`.
6. Run until the requested duration ends, SIGINT/SIGTERM, or any station exits — a station exiting
   on its own stops the whole simulation (its log path is reported).
7. Stop stations (SIGINT, then SIGTERM after a grace period), close sockets, write final statistics.

## 6. Observability

Per node, per reporting interval and cumulative: frames queued, transmitted, dropped (queue full,
no position, PHY not fitting the channel, lost on the backhaul), received and forwarded, decoded but
ignored (no stream of
that station uses the channel_id), and receive losses by cause (half duplex, width mismatch,
undecodable by reason, signal, collision, backhaul). Per channel: frames, **busy fraction** (time carrying at
least one transmission, ≤ 100 %) and **overlapped airtime** (share of summed frame airtime spent
overlapping another frame, i.e. collisions). Written as a periodic log line and as JSON lines to
`<run_dir>/stats.jsonl` (`"kind": "interval"` and a final `"kind": "total"`).

The real stations' own statistics (wfb-cli / JSON API on the allocated `stats_port`/`api_port`)
remain available and reflect the simulated RSSI and losses.

## 7. Scenario file

YAML; unknown keys are errors. Paths are relative to the scenario file.

| Key | Default | Meaning |
|---|---|---|
| `seed` | 1 | random seed (backoff, RSSI jitter, packet errors, shadowing) |
| `report_interval_s` | 5 | statistics interval |
| `radio_profiles` | — | additional radio profiles, same fields as `radio_profiles.yaml` (built-ins cannot be redefined) |
| `medium.carrier_sense_dbm` | unset | one carrier-sense level for all radios; unset = each radio's MCS 0 sensitivity |
| `medium.extra_path_loss_db` | 0 | added to every path |
| `medium.shadowing_sigma_db` | 0 | static log-normal shadowing per node pair |
| `medium.rssi_jitter_db` | 1.0 | per-frame, per-chain RSSI spread |
| `medium.queue_frames` | 64 | transmit queue per node |
| `medium.ground` | unset | `{alt_m, relative_permittivity: 15, polarization: vertical\|horizontal, roughness_m: 0}`: two-ray path loss over flat ground (§3.1); unset = free space |
| `medium.adjacent_channel_rejection_db` | `{adjacent: 16, alternate: 32, beyond: 50}` | rejection of transmissions on other channels (§3.1) |
| `medium.fading` | unset | `{k_factor_db, coherence_ms}`: Rician fading per chain (§3.1); unset = none |
| `nodes[].name` | required | unique |
| `nodes[].radio` | required | radio profile name |
| `nodes[].channel` | required | IEEE 802.11 channel number (2.4 / 5 GHz) |
| `nodes[].width_mhz` | 20 | channel width: 5, 10, 20, 40, 80, 160 |
| `nodes[].antenna.gain_dbi` | required | peak gain; alone = isotropic |
| `nodes[].antenna.beamwidth_deg` | unset | `{horizontal, vertical}` full half-power widths, either or both; a missing plane is omnidirectional |
| `nodes[].antenna.max_attenuation_db` | 30 | pattern floor below peak (3GPP TR 38.901 A_max) |
| `nodes[].antenna.pointing` | required with `beamwidth_deg` | `{azimuth_deg, elevation_deg: 0}` (azimuth only with a horizontal beamwidth), or `{track: <node>}` for an ideal tracker |
| `nodes[].tx_power_dbm` | profile value | |
| `nodes[].tx` | true | false = receive-only (`wifi_txpower: 'off'` for that cluster node) |
| `nodes[].backhaul` | `{preset: lan}` | `{preset: lan\|cable\|5g\|lte\|starlink}` or `{latency_ms, jitter_ms, loss}` (§3.5) |
| `nodes[].position` | required | exactly one of `static: {lat, lon, alt_m}`, `waypoints: {end: hold\|loop, points: [{t_s, lat, lon, alt_m}, …]}`, `mpfc: {host: 127.0.0.1, port: 1883, topic, stale_after_s: 3}`, `px4_sih: {port, stale_after_s: 3}` (PX4 SIH SITL's HIL_STATE_QUATERNION, sent to UDP 127.0.0.1:19410 + instance) |
| `stations[].name` | required | unique |
| `stations[].config` | required | the user's wfb-ng config file |
| `stations[].profiles` | required | profiles to run |
| `stations[].nodes` | required | the station's nodes; every node belongs to exactly one station |
| `stations[].keys` | required | `{name in conf_dir: source key file}` |

## 8. Not covered

RF reality beyond §3.1 (terrain, earth bulge and Fresnel-zone obstruction — every path is line of
sight over flat ground — speed-dependent fading, measured antenna patterns, external interference and
noise above the receivers' own floor, carrier sense triggered by adjacent channels), tracker slew and
lag, driver and hardware behaviour (whether a given chip honours carrier sense when injecting,
rfkill, USB hot-plug, node RAM/CPU limits), and sub-millisecond timing. Those remain bench and field
work.
