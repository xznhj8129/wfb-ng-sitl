"""wfb-ng cluster datagrams (wfb-ng 26.11): station->node injection and node->station forwarder packets.

Definitions mirror src/wifibroadcast.hpp (ieee80211_header, wrxfwd_t, RX_ANT_MAX) and
src/tx.cpp RemoteTransmitter::inject_packet. Payloads (wfb session/data packets) stay opaque.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

from .radiotap import PhyParams, parse_radiotap

RX_ANT_MAX = 4
IEEE80211_HEADER_BYTES = 24
_CHANNEL_ID_OFFSET = 12          # SRC_MAC_THIRD_BYTE: last four bytes of the source MAC
_WFB_MAC_PREFIX = b"\x57\x42"     # 'W' 'B'
_FWMARK = struct.Struct("!I")
_CHANNEL_ID = struct.Struct("!I")

_ANT_UNUSED = 0xFF
_RSSI_UNUSED = -128               # SCHAR_MIN
_NOISE_UNUSED = 127               # SCHAR_MAX
_FWD_HEADER = struct.Struct(f"!B{RX_ANT_MAX}B{RX_ANT_MAX}b{RX_ANT_MAX}bHBB")


class WireError(ValueError):
    pass


@dataclass(frozen=True)
class ChannelId:
    """wfb-ng channel: one unidirectional stream of one link. channel_id = (link_id << 8) | radio_port."""

    link_id: int
    radio_port: int

    @classmethod
    def from_u32(cls, value: int) -> "ChannelId":
        return cls(link_id=value >> 8, radio_port=value & 0xFF)

    def __str__(self) -> str:
        return f"link 0x{self.link_id:06x} port 0x{self.radio_port:02x}"


@dataclass(frozen=True)
class InjectionDatagram:
    """A frame a station hands to a node for transmission."""

    fwmark: int
    phy: PhyParams
    channel: ChannelId
    mpdu_bytes: int      # 802.11 header + wfb packet + FCS: what occupies the air
    payload: bytes       # wfb packet (after the 802.11 header), forwarded unchanged

    @classmethod
    def parse(cls, datagram: bytes) -> "InjectionDatagram":
        if len(datagram) < _FWMARK.size:
            raise WireError(f"injection datagram truncated: {len(datagram)} bytes")
        (fwmark,) = _FWMARK.unpack_from(datagram)
        phy, rtap_len = parse_radiotap(datagram[_FWMARK.size:])
        hdr_start = _FWMARK.size + rtap_len
        body_start = hdr_start + IEEE80211_HEADER_BYTES
        if len(datagram) <= body_start:
            raise WireError(f"injection datagram has no wfb packet ({len(datagram)} bytes)")
        mac_tail = datagram[hdr_start + _CHANNEL_ID_OFFSET - 2:hdr_start + _CHANNEL_ID_OFFSET]
        if mac_tail != _WFB_MAC_PREFIX:
            raise WireError(f"source MAC is not a wfb-ng address ({mac_tail.hex()})")
        (channel_id,) = _CHANNEL_ID.unpack_from(datagram, hdr_start + _CHANNEL_ID_OFFSET)
        payload = datagram[body_start:]
        return cls(
            fwmark=fwmark,
            phy=phy,
            channel=ChannelId.from_u32(channel_id),
            mpdu_bytes=IEEE80211_HEADER_BYTES + len(payload) + 4,
            payload=payload,
        )


@dataclass(frozen=True)
class ForwarderHeader:
    """wrxfwd_t: receive metadata a node's forwarder attaches to every packet."""

    rssi_dbm: tuple[int, ...]     # one entry per receive chain, antenna index = position
    noise_dbm: tuple[int, ...]
    freq_mhz: int
    mcs_index: int
    bandwidth_mhz: int
    wlan_idx: int = 0

    def pack(self) -> bytes:
        chains = len(self.rssi_dbm)
        if not 1 <= chains <= RX_ANT_MAX or len(self.noise_dbm) != chains:
            raise WireError(f"{chains} receive chains (max {RX_ANT_MAX}), {len(self.noise_dbm)} noise values")
        pad = RX_ANT_MAX - chains
        antennas = tuple(range(chains)) + (_ANT_UNUSED,) * pad
        rssi = tuple(_clamp_int8(v) for v in self.rssi_dbm) + (_RSSI_UNUSED,) * pad
        noise = tuple(_clamp_int8(v) for v in self.noise_dbm) + (_NOISE_UNUSED,) * pad
        return _FWD_HEADER.pack(self.wlan_idx, *antennas, *rssi, *noise,
                                self.freq_mhz, self.mcs_index, self.bandwidth_mhz)


def forwarder_datagram(header: ForwarderHeader, payload: bytes) -> bytes:
    return header.pack() + payload


def _clamp_int8(value: int) -> int:
    # -128 and 127 are wfb-ng's "unused" markers; real readings stay inside them.
    return max(-127, min(126, value))
