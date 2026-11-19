"""Radiotap TX header as built by wfb-ng's init_radiotap_header (wfb-ng 26.11 src/wifibroadcast.cpp).

wfb-ng emits exactly two templates: HT (TX_FLAGS + MCS) and VHT (TX_FLAGS + VHT). Anything else is
rejected: the simulator must not guess at PHY parameters it cannot read.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import Enum


class RadiotapError(ValueError):
    pass


class PhyMode(Enum):
    HT = "ht"
    VHT = "vht"


@dataclass(frozen=True)
class PhyParams:
    """PHY parameters of one injected frame. `bandwidth_mhz` is the occupied width per radiotap."""

    mode: PhyMode
    mcs_index: int        # HT: 0..31 (encodes spatial streams), VHT: 0..9
    nss: int              # spatial streams
    bandwidth_mhz: int    # 20, 40, 80, 160 (a 10 MHz channel is signalled as 20, see phy.py)
    short_gi: bool
    stbc: bool
    ldpc: bool

    @property
    def rate_mcs(self) -> int:
        """MCS within one spatial stream (HT MCS 8 = MCS 0 on two streams)."""
        return self.mcs_index % 8 if self.mode is PhyMode.HT else self.mcs_index


# Radiotap present-bitmap fields wfb-ng uses: bit -> (alignment, size)
_TX_FLAGS = 15
_MCS = 19
_VHT = 21
_FIELDS = {_TX_FLAGS: (2, 2), _MCS: (1, 3), _VHT: (2, 12)}
_EXT_BIT = 31

# HT MCS field (radiotap.org "MCS")
_MCS_BW_MASK = 0x03
_MCS_BW = {0: 20, 1: 40, 2: 20, 3: 20}      # 20, 40, 20L, 20U
_MCS_SGI = 0x04
_MCS_FEC_LDPC = 0x10
_MCS_STBC_SHIFT = 5
_MCS_STBC_MASK = 0x60

# VHT field (radiotap.org "VHT")
_VHT_FLAG_STBC = 0x01
_VHT_FLAG_SGI = 0x04
_VHT_BW = {0: 20, 1: 40, 2: 20, 3: 20, 4: 80, 5: 40, 6: 40, 7: 20, 8: 20, 9: 20, 10: 20, 11: 160}
_VHT_CODING_LDPC_USER0 = 0x01

_HDR = struct.Struct("<BBHI")   # version, pad, length, present


def parse_radiotap(buf: bytes) -> tuple[PhyParams, int]:
    """Parse the radiotap header at the start of `buf`. Returns (PhyParams, header length)."""
    if len(buf) < _HDR.size:
        raise RadiotapError(f"radiotap header truncated: {len(buf)} bytes")
    version, _pad, length, present = _HDR.unpack_from(buf)
    if version != 0:
        raise RadiotapError(f"radiotap version {version}")
    if length > len(buf):
        raise RadiotapError(f"radiotap length {length} exceeds datagram ({len(buf)})")
    if present & (1 << _EXT_BIT):
        raise RadiotapError("extended radiotap present bitmap is not emitted by wfb-ng")

    unknown = [bit for bit in range(32) if present & (1 << bit) and bit not in _FIELDS]
    if unknown:
        raise RadiotapError(f"unexpected radiotap fields {unknown} (present=0x{present:08x})")

    offset = _HDR.size
    fields: dict[int, bytes] = {}
    for bit in sorted(_FIELDS):
        if not present & (1 << bit):
            continue
        align, size = _FIELDS[bit]
        offset = (offset + align - 1) // align * align
        if offset + size > length:
            raise RadiotapError(f"radiotap field {bit} overruns header length {length}")
        fields[bit] = buf[offset:offset + size]
        offset += size

    if _MCS in fields and _VHT in fields:
        raise RadiotapError("radiotap carries both MCS and VHT fields")
    if _MCS in fields:
        return _parse_ht(fields[_MCS]), length
    if _VHT in fields:
        return _parse_vht(fields[_VHT]), length
    raise RadiotapError("radiotap header carries neither MCS nor VHT field")


def _parse_ht(field: bytes) -> PhyParams:
    _known, flags, mcs = field
    return PhyParams(
        mode=PhyMode.HT,
        mcs_index=mcs,
        nss=mcs // 8 + 1,
        bandwidth_mhz=_MCS_BW[flags & _MCS_BW_MASK],
        short_gi=bool(flags & _MCS_SGI),
        stbc=bool((flags & _MCS_STBC_MASK) >> _MCS_STBC_SHIFT),
        ldpc=bool(flags & _MCS_FEC_LDPC),
    )


def _parse_vht(field: bytes) -> PhyParams:
    _known, flags, bw_code, mcs_nss0, _m1, _m2, _m3, coding, _group, _aid = struct.unpack("<HBBBBBBBBH", field)
    if bw_code not in _VHT_BW:
        raise RadiotapError(f"unknown VHT bandwidth code {bw_code}")
    nss = mcs_nss0 & 0x0F
    if nss == 0:
        raise RadiotapError("VHT user 0 has zero spatial streams")
    return PhyParams(
        mode=PhyMode.VHT,
        mcs_index=mcs_nss0 >> 4,
        nss=nss,
        bandwidth_mhz=_VHT_BW[bw_code],
        short_gi=bool(flags & _VHT_FLAG_SGI),
        stbc=bool(flags & _VHT_FLAG_STBC),
        ldpc=bool(coding & _VHT_CODING_LDPC_USER0),
    )
