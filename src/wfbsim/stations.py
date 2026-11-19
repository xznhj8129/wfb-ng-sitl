"""Stations: real wfb-server processes in cluster mode whose nodes are simulated (CONTRACT.md §4)."""

from __future__ import annotations

import asyncio
import ipaddress
import json
import logging
import os
import shutil
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

from .scenario import Scenario, StationConfig
from .wire import ChannelId

log = logging.getLogger(__name__)

# Address and port plan (CONTRACT.md §4), visible in one place.
NODE_NETWORK = ipaddress.IPv4Network("127.0.1.0/24")   # one loopback address per simulated node
SERVER_ADDRESS = "127.0.0.1"
BASE_PORT_NODE = 11000                                  # wfb-ng default; node addresses differ
STATION_BASE_PORT_SERVER = 20000                        # station i: 20000 + i * STATION_PORT_STRIDE
STATION_PORT_STRIDE = 100
STATION_API_PORT_BASE = 30000                           # station i, profile k: 30000 + i*20 + 2k (+1)
STATION_API_PORT_STRIDE = 20
SIM_WLAN = "sim0"
STOP_GRACE_S = 5.0


class StationError(RuntimeError):
    pass


@dataclass(frozen=True)
class ServiceBinding:
    """One wfb-ng service on one node, as wfb-ng's cluster code allocated it."""

    key: str                       # "<profile>_<service>"
    link_id: int
    stream_rx: int | None
    stream_tx: int | None
    tx_port_base: int
    wlan_count: int
    aggregator: tuple[str, int]    # station aggregator (wfb_rx -a) for stream_rx


@dataclass(frozen=True)
class NodeBinding:
    node_ip: str
    services: tuple[ServiceBinding, ...]

    def aggregators_for(self, channel: ChannelId) -> tuple[tuple[str, int], ...]:
        """Aggregators a real node's `wfb_rx -f -p P -i L` forwarders would feed for this channel."""
        return tuple(s.aggregator for s in self.services
                     if s.stream_rx is not None and s.link_id == channel.link_id and s.stream_rx == channel.radio_port)

    def tx_ports(self) -> tuple[int, ...]:
        """Ports a real node's `wfb_tx -I` injectors would listen on (one per wlan, services with TX)."""
        return tuple(s.tx_port_base + wlan for s in self.services if s.stream_tx is not None
                     for wlan in range(s.wlan_count))


@dataclass(frozen=True)
class WfbEnvironment:
    """The wfb-ng installation wfbsim runs (the binaries next to this Python interpreter)."""

    bin_dir: Path
    wfb_server: Path

    @classmethod
    def current(cls) -> "WfbEnvironment":
        bin_dir = Path(sys.executable).parent
        missing = [name for name in ("wfb-server", "wfb_rx", "wfb_tx") if not (bin_dir / name).is_file()]
        if missing:
            raise StationError(f"{missing} not found in {bin_dir}; build the environment with scripts/setup-env.sh")
        return cls(bin_dir=bin_dir, wfb_server=bin_dir / "wfb-server")


@dataclass(frozen=True)
class StationPlan:
    station: StationConfig
    index: int
    directory: Path
    node_ips: dict[str, str]            # node name -> simulated node address
    tx_enabled: dict[str, bool]         # node name -> may transmit
    base_port_server: int
    profile_ports: dict[str, tuple[int, int]]   # profile -> (stats_port, api_port)

    @property
    def config_file(self) -> Path:
        return self.directory / "station.cfg"

    @property
    def conf_dir(self) -> Path:
        return self.directory / "conf"

    @property
    def log_file(self) -> Path:
        return self.directory / "server.log"

    def overlay(self, env: WfbEnvironment) -> str:
        nodes = {self.node_ips[name]: {"wlans": [SIM_WLAN], "wifi_txpower": None if self.tx_enabled[name] else "off"}
                 for name in self.station.nodes}
        lines = [
            "",
            f"# ---- wfbsim overlay for station {self.station.name!r} (CONTRACT.md §4); later keys win ----",
            "[path]",
            f"conf_dir = {str(self.conf_dir)!r}",
            f"bin_dir = {str(env.bin_dir)!r}",
            f"tmp_dir = {str(self.directory)!r}",
            f"log_dir = {str(self.directory)!r}",
            "",
            "[cluster]",
            f"nodes = {nodes!r}",
            f"server_address = {SERVER_ADDRESS!r}",
            f"base_port_server = {self.base_port_server}",
            f"base_port_node = {BASE_PORT_NODE}",
        ]
        for profile, (stats_port, api_port) in self.profile_ports.items():
            lines += ["", f"[{profile}]", f"stats_port = {stats_port}", f"api_port = {api_port}"]
        return "\n".join(lines) + "\n"

    def write(self, env: WfbEnvironment) -> None:
        for value in (self.conf_dir, self.directory, env.bin_dir):
            if "%" in str(value):
                raise StationError(f"path {value} contains '%', which wfb-ng's config parser interpolates")
        self.conf_dir.mkdir(parents=True, exist_ok=True)
        user_config = self.station.config_path.read_text(encoding="utf-8")
        self.config_file.write_text(user_config.rstrip("\n") + "\n" + self.overlay(env), encoding="utf-8")
        for conf_name, source in self.station.keys.items():
            target = self.conf_dir / conf_name
            shutil.copyfile(source, target)
            target.chmod(0o600)


def plan_stations(scenario: Scenario, run_dir: Path) -> list[StationPlan]:
    hosts = NODE_NETWORK.hosts()
    node_ips = {node.name: str(next(hosts)) for node in scenario.nodes}
    plans = []
    for index, station in enumerate(scenario.stations):
        api_base = STATION_API_PORT_BASE + index * STATION_API_PORT_STRIDE
        plans.append(StationPlan(
            station=station,
            index=index,
            directory=run_dir / "stations" / station.name,
            node_ips={name: node_ips[name] for name in station.nodes},
            tx_enabled={name: scenario.node(name).tx_enabled for name in station.nodes},
            base_port_server=STATION_BASE_PORT_SERVER + index * STATION_PORT_STRIDE,
            profile_ports={p: (api_base + 2 * k, api_base + 2 * k + 1) for k, p in enumerate(station.profiles)},
        ))
    return plans


def compute_bindings(plan: StationPlan) -> dict[str, NodeBinding]:
    """Ask wfb-ng (station_map, in a subprocess) for this station's node bindings."""
    env = dict(os.environ, WIFIBROADCAST_CFG=str(plan.config_file))
    result = subprocess.run([sys.executable, "-m", "wfbsim.station_map", *plan.station.profiles],
                            cwd=plan.directory, env=env, capture_output=True, text=True)
    if result.returncode != 0:
        raise StationError(f"station {plan.station.name!r}: wfb-ng rejected the configuration:\n{result.stderr.strip()}")
    raw = json.loads(result.stdout)
    bindings = {}
    for node_ip, services in raw.items():
        bindings[node_ip] = NodeBinding(node_ip=node_ip, services=tuple(
            ServiceBinding(
                key=key,
                link_id=s["link_id"],
                stream_rx=s["stream_rx"],
                stream_tx=s["stream_tx"],
                tx_port_base=s["tx_port_base"],
                wlan_count=len(s["wlans"]),
                aggregator=(s["rx_fwd"][0], s["rx_fwd"][1]),
            ) for key, s in services.items()))
    expected = set(plan.node_ips.values())
    if set(bindings) != expected:
        raise StationError(f"station {plan.station.name!r}: wfb-ng bound nodes {sorted(bindings)}, expected {sorted(expected)}")
    return bindings


class StationProcess:
    """A running `wfb-server --cluster manual` for one station."""

    def __init__(self, plan: StationPlan, env: WfbEnvironment) -> None:
        self.plan = plan
        self.env = env
        self.process: asyncio.subprocess.Process | None = None
        self._log = None

    @property
    def name(self) -> str:
        return self.plan.station.name

    async def start(self) -> None:
        self._log = self.plan.log_file.open("ab")
        env = dict(os.environ, WIFIBROADCAST_CFG=str(self.plan.config_file),
                   PATH=f"{self.env.bin_dir}{os.pathsep}{os.environ.get('PATH', '')}")
        self.process = await asyncio.create_subprocess_exec(
            str(self.env.wfb_server), "--profiles", *self.plan.station.profiles, "--cluster", "manual",
            cwd=self.plan.directory, env=env, stdout=self._log, stderr=asyncio.subprocess.STDOUT,
            start_new_session=True)
        log.info("station %s: wfb-server pid %d, profiles %s, log %s",
                 self.name, self.process.pid, list(self.plan.station.profiles), self.plan.log_file)

    async def wait(self) -> int:
        assert self.process is not None
        return await self.process.wait()

    async def stop(self) -> None:
        if self.process is None or self.process.returncode is not None:
            self._close_log()
            return
        # SIGINT to wfb-server alone: it stops its own wfb_rx/wfb_tx children (signalling them first makes
        # it report their deaths as a crash). Escalate to the whole process group only if it hangs.
        for sig, signal_group in ((signal.SIGINT, False), (signal.SIGTERM, True), (signal.SIGKILL, True)):
            try:
                if signal_group:
                    os.killpg(self.process.pid, sig)
                else:
                    os.kill(self.process.pid, sig)
            except ProcessLookupError:
                break
            try:
                await asyncio.wait_for(self.process.wait(), STOP_GRACE_S)
                break
            except asyncio.TimeoutError:
                log.warning("station %s did not stop on %s", self.name, sig.name)
        self._close_log()

    def _close_log(self) -> None:
        if self._log is not None:
            self._log.close()
            self._log = None
