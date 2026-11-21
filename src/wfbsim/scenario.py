"""Scenario file: nodes (simulated radios), stations (real wfb-server instances), medium settings."""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

from .antenna import AntennaConfig, TrackPointing, antenna_config
from .config_reader import ConfigError, ConfigReader
from .phy import CHANNEL_WIDTHS_MHZ, channel_frequency_mhz
from .positions import PositionSource, position_source
from .profiles import RadioProfile, load_profiles

# Medium defaults (CONTRACT.md §3), visible in one place.
# Carrier sense: by default each receiver senses a transmission at or above its own MCS0 sensitivity
# (a preamble it could decode it can detect). carrier_sense_dbm overrides that for every radio, e.g.
# -82 for the 802.11 minimum preamble-detect requirement (more hidden nodes).
DEFAULT_RSSI_JITTER_DB = 1.0
DEFAULT_QUEUE_FRAMES = 64
DEFAULT_REPORT_INTERVAL_S = 5.0
DEFAULT_CHANNEL_WIDTH_MHZ = 20


@dataclass(frozen=True)
class MediumConfig:
    carrier_sense_dbm: float | None    # None: each receiver's MCS0 sensitivity
    extra_path_loss_db: float
    shadowing_sigma_db: float
    rssi_jitter_db: float
    queue_frames: int


@dataclass(frozen=True)
class NodeConfig:
    name: str
    radio: RadioProfile
    channel: int
    freq_mhz: int
    width_mhz: int
    antenna: AntennaConfig
    tx_power_dbm: float
    tx_enabled: bool          # False: receive-only (wfb-ng cluster wifi_txpower 'off')
    position: PositionSource


@dataclass(frozen=True)
class StationConfig:
    name: str
    config_path: Path                 # the user's wfb-ng config for this station
    profiles: tuple[str, ...]
    nodes: tuple[str, ...]
    keys: Mapping[str, Path]          # file name in the station's conf_dir -> source key file


@dataclass(frozen=True)
class Scenario:
    path: Path
    seed: int
    report_interval_s: float
    medium: MediumConfig
    nodes: tuple[NodeConfig, ...]
    stations: tuple[StationConfig, ...]

    def node(self, name: str) -> NodeConfig:
        for node in self.nodes:
            if node.name == name:
                return node
        raise KeyError(name)


def load_scenario(path: Path, clock: Any = time.monotonic) -> Scenario:
    path = path.resolve()
    with path.open(encoding="utf-8") as f:
        data = yaml.safe_load(f)
    root = ConfigReader(data, path.name)
    base = path.parent

    profiles = load_profiles(root.mapping("radio_profiles", {}), path.name)

    m = ConfigReader(root.mapping("medium", {}), f"{path.name}.medium")
    medium = MediumConfig(
        carrier_sense_dbm=m.float("carrier_sense_dbm", None),
        extra_path_loss_db=m.float("extra_path_loss_db", 0.0),
        shadowing_sigma_db=m.float("shadowing_sigma_db", 0.0),
        rssi_jitter_db=m.float("rssi_jitter_db", DEFAULT_RSSI_JITTER_DB),
        queue_frames=m.int("queue_frames", DEFAULT_QUEUE_FRAMES),
    )
    m.done()

    nodes = tuple(_node(item, f"{path.name}.nodes[{i}]", profiles, clock)
                  for i, item in enumerate(root.list("nodes")))
    names = [n.name for n in nodes]
    duplicates = sorted({n for n in names if names.count(n) > 1})
    if duplicates:
        raise ConfigError(f"{path.name}: duplicate node names {duplicates}")
    _check_tracking(path.name, nodes)

    stations = tuple(_station(item, f"{path.name}.stations[{i}]", base)
                     for i, item in enumerate(root.list("stations")))
    _check_ownership(path.name, names, stations)

    scenario = Scenario(
        path=path,
        seed=root.int("seed", 1),
        report_interval_s=root.float("report_interval_s", DEFAULT_REPORT_INTERVAL_S),
        medium=medium,
        nodes=nodes,
        stations=stations,
    )
    root.done()
    return scenario


def _node(data: Any, where: str, profiles: Mapping[str, RadioProfile], clock: Any) -> NodeConfig:
    r = ConfigReader(data, where)
    name = r.str("name")
    radio_name = r.str("radio")
    if radio_name not in profiles:
        raise ConfigError(f"{where}: unknown radio profile {radio_name!r} (known: {sorted(profiles)})")
    radio = profiles[radio_name]
    channel = r.int("channel")
    width = r.int("width_mhz", DEFAULT_CHANNEL_WIDTH_MHZ)
    if width not in CHANNEL_WIDTHS_MHZ:
        raise ConfigError(f"{where}: width_mhz {width} not in {CHANNEL_WIDTHS_MHZ}")
    node = NodeConfig(
        name=name,
        radio=radio,
        channel=channel,
        freq_mhz=channel_frequency_mhz(channel),
        width_mhz=width,
        antenna=antenna_config(r.mapping("antenna"), f"{where}.antenna"),
        tx_power_dbm=r.float("tx_power_dbm", radio.tx_power_dbm),
        tx_enabled=r.bool("tx", True),
        position=position_source(r.mapping("position"), f"{where}.position", clock),
    )
    r.done()
    return node


def _station(data: Any, where: str, base: Path) -> StationConfig:
    r = ConfigReader(data, where)
    config_path = (base / r.str("config")).resolve()
    if not config_path.is_file():
        raise ConfigError(f"{where}: config file {config_path} not found")
    keys: dict[str, Path] = {}
    for conf_name, source in r.mapping("keys").items():
        key_path = (base / str(source)).resolve()
        if "/" in conf_name or not key_path.is_file():
            raise ConfigError(f"{where}.keys: {conf_name!r} -> {key_path} (name must be a bare file name, "
                              f"source must exist)")
        keys[conf_name] = key_path
    station = StationConfig(
        name=r.str("name"),
        config_path=config_path,
        profiles=tuple(str(p) for p in r.list("profiles")),
        nodes=tuple(str(n) for n in r.list("nodes")),
        keys=keys,
    )
    r.done()
    if not station.profiles or not station.nodes:
        raise ConfigError(f"{where}: a station needs at least one profile and one node")
    return station


def _check_tracking(where: str, nodes: tuple[NodeConfig, ...]) -> None:
    names = {n.name for n in nodes}
    for node in nodes:
        pointing = node.antenna.pointing
        if isinstance(pointing, TrackPointing) and (pointing.target not in names or pointing.target == node.name):
            raise ConfigError(f"{where}: node {node.name!r} tracks {pointing.target!r}, which is not another node")


def _check_ownership(where: str, node_names: list[str], stations: tuple[StationConfig, ...]) -> None:
    owner: dict[str, str] = {}
    for station in stations:
        for node in station.nodes:
            if node not in node_names:
                raise ConfigError(f"{where}: station {station.name!r} uses unknown node {node!r}")
            if node in owner:
                raise ConfigError(f"{where}: node {node!r} belongs to both {owner[node]!r} and {station.name!r}")
            owner[node] = station.name
    orphans = sorted(set(node_names) - set(owner))
    if orphans:
        raise ConfigError(f"{where}: nodes without a station: {orphans}")
    names = [s.name for s in stations]
    if len(set(names)) != len(names):
        raise ConfigError(f"{where}: duplicate station names")
