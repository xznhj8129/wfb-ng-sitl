"""Simulation lifecycle (CONTRACT.md §5)."""

from __future__ import annotations

import asyncio
import logging
import signal
from dataclasses import dataclass
from pathlib import Path

from .medium import EventScheduler, Medium, RadioNode
from .node import NodeSockets
from .scenario import Scenario
from .stations import (NodeBinding, StationPlan, StationProcess, WfbEnvironment, compute_bindings,
                       plan_stations)
from .stats import StatsReporter

log = logging.getLogger(__name__)


class StationExited(RuntimeError):
    pass


@dataclass(frozen=True)
class PreparedRun:
    run_dir: Path
    env: WfbEnvironment
    plans: list[StationPlan]
    bindings: dict[str, NodeBinding]     # node address -> binding

    def describe(self, scenario: Scenario) -> str:
        lines = [f"run directory: {self.run_dir}", "", "nodes:"]
        for plan in self.plans:
            for name in plan.station.nodes:
                ip = plan.node_ips[name]
                node = scenario.node(name)
                binding = self.bindings[ip]
                lines.append(f"  {name:<14} {ip:<12} station={plan.station.name:<10} ch {node.channel} "
                             f"({node.freq_mhz} MHz, {node.width_mhz} MHz) {node.radio.name} "
                             f"tx={'yes' if node.tx_enabled else 'no'} antenna {node.antenna.describe()} "
                             f"injector ports={list(binding.tx_ports())}")
        lines += ["", "stations:"]
        for plan in self.plans:
            ports = ", ".join(f"{p}: stats {s} api {a}" for p, (s, a) in plan.profile_ports.items())
            lines.append(f"  {plan.station.name:<14} base_port_server={plan.base_port_server}  {ports}")
            lines.append(f"  {'':<14} config {plan.config_file}")
        return "\n".join(lines)


def prepare(scenario: Scenario, run_dir: Path) -> PreparedRun:
    """Write station directories and ask wfb-ng for every station's bindings."""
    env = WfbEnvironment.current()
    run_dir.mkdir(parents=True, exist_ok=False)
    plans = plan_stations(scenario, run_dir)
    bindings: dict[str, NodeBinding] = {}
    for plan in plans:
        plan.write(env)
        bindings.update(compute_bindings(plan))
    return PreparedRun(run_dir=run_dir, env=env, plans=plans, bindings=bindings)


class Simulation:
    def __init__(self, scenario: Scenario, prepared: PreparedRun, duration_s: float | None) -> None:
        self.scenario = scenario
        self.prepared = prepared
        self.duration_s = duration_s
        self._failure: asyncio.Future[BaseException] | None = None
        self._stop = asyncio.Event()

    def _fail(self, exc: BaseException) -> None:
        if self._failure is not None and not self._failure.done():
            self._failure.set_result(exc)

    async def run(self) -> int:
        loop = asyncio.get_running_loop()
        self._failure = loop.create_future()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, self._stop.set)

        scheduler = EventScheduler(loop, on_error=self._fail)
        medium = Medium(self.scenario.medium, scheduler, self.scenario.seed)
        sockets: list[NodeSockets] = []
        nodes: list[RadioNode] = []
        for plan in self.prepared.plans:
            for name in plan.station.nodes:
                ip = plan.node_ips[name]
                node_sockets = NodeSockets(ip)
                node = RadioNode(config=self.scenario.node(name), ip=ip, binding=self.prepared.bindings[ip],
                                 forward=node_sockets.send)
                medium.add_node(node)
                sockets.append(node_sockets)
                nodes.append(node)
        medium.finalize()

        stations = [StationProcess(plan, self.prepared.env) for plan in self.prepared.plans]
        reporter = StatsReporter(self.prepared.run_dir / "stats.jsonl")
        t0 = loop.time()
        tasks: list[asyncio.Task] = []
        exit_code = 0
        try:
            for node in nodes:
                node.config.position.start(t0)
            for node_sockets, node in zip(sockets, nodes):
                await node_sockets.open(node, medium, self._fail)
            for station in stations:
                await station.start()
                tasks.append(asyncio.create_task(self._watch(station)))
            tasks.append(asyncio.create_task(self._report_loop(reporter, medium, t0)))

            # Only the waiter tasks created here get cancelled; the failure future itself must stay intact.
            stop_waiters = [asyncio.create_task(self._stop.wait())]
            if self.duration_s is not None:
                stop_waiters.append(asyncio.create_task(asyncio.sleep(self.duration_s)))
            await asyncio.wait([self._failure, *stop_waiters], return_when=asyncio.FIRST_COMPLETED)
            for waiter in stop_waiters:
                waiter.cancel()
            if self._failure.done():
                failure = self._failure.result()
                log.error("simulation stopped: %s", failure, exc_info=failure if not isinstance(failure, StationExited) else None)
                exit_code = 1
        finally:
            for task in tasks:
                task.cancel()
            for station in stations:
                await station.stop()
            for node_sockets in sockets:
                node_sockets.close()
            for node in nodes:
                node.config.position.stop()
            elapsed = loop.time() - t0
            reporter.summary(loop.time() - t0, elapsed, [(n.name, n.counters) for n in medium.nodes],
                             sorted(medium.channel_counters.items()))
            reporter.close()
            log.info("statistics: %s", self.prepared.run_dir / "stats.jsonl")
        return exit_code

    async def _watch(self, station: StationProcess) -> None:
        code = await station.wait()
        self._fail(StationExited(f"station {station.name} exited with code {code}; see {station.plan.log_file}"))

    async def _report_loop(self, reporter: StatsReporter, medium: Medium, t0: float) -> None:
        interval = self.scenario.report_interval_s
        loop = asyncio.get_running_loop()
        last = t0
        while True:
            await asyncio.sleep(interval)
            now = loop.time()
            reporter.report(now - t0, now - last, [(n.name, n.counters) for n in medium.nodes],
                            sorted(medium.channel_counters.items()))
            last = now
