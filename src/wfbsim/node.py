"""Network side of a simulated node: the UDP sockets a real wfb-ng cluster node would own (CONTRACT.md §2)."""

from __future__ import annotations

import asyncio
import logging
from typing import Callable

from .medium import Medium, RadioNode
from .wire import InjectionDatagram

log = logging.getLogger(__name__)


class _InjectorProtocol(asyncio.DatagramProtocol):
    """Receives injection datagrams on one `wfb_tx -I` port of a node."""

    def __init__(self, node: RadioNode, medium: Medium, port: int, on_error: Callable[[BaseException], None]) -> None:
        self.node = node
        self.medium = medium
        self.port = port
        self.on_error = on_error

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            frame = InjectionDatagram.parse(data)
        except ValueError as exc:
            # wfb-ng speaks a fixed format; anything else is a contract violation, not noise.
            self.on_error(RuntimeError(f"node {self.node.name} {self.node.ip}:{self.port}: bad injection datagram "
                                       f"from {addr} ({len(data)} bytes, head {data[:48].hex()}): {exc}"))
            return
        self.medium.offer(self.node, frame)

    def error_received(self, exc: Exception) -> None:
        self.on_error(exc)


class NodeSockets:
    """One send socket bound to the node address (aggregators see the node IP), one socket per injector port."""

    def __init__(self, ip: str) -> None:
        self.ip = ip
        self._sender: asyncio.DatagramTransport | None = None
        self._injectors: list[asyncio.DatagramTransport] = []

    async def open(self, node: RadioNode, medium: Medium, on_error: Callable[[BaseException], None]) -> None:
        loop = asyncio.get_running_loop()
        self._sender, _ = await loop.create_datagram_endpoint(asyncio.DatagramProtocol, local_addr=(self.ip, 0))
        for port in node.binding.tx_ports():
            transport, _ = await loop.create_datagram_endpoint(
                lambda port=port: _InjectorProtocol(node, medium, port, on_error), local_addr=(self.ip, port))
            self._injectors.append(transport)
        log.info("node %-12s %s  injector ports %s", node.name, self.ip, list(node.binding.tx_ports()) or "none (rx only)")

    def send(self, datagram: bytes, destinations: tuple[tuple[str, int], ...]) -> None:
        assert self._sender is not None
        for destination in destinations:
            self._sender.sendto(datagram, destination)

    def close(self) -> None:
        for transport in self._injectors:
            transport.close()
        if self._sender is not None:
            self._sender.close()
