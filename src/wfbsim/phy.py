"""802.11 HT/VHT frame airtime and channel access timing.

Sources: IEEE 802.11-2016 HT (clause 19) and VHT (clause 21) PPDU timing, mixed-format preambles.
wfb-ng signals a 10 MHz channel as 20 MHz in radiotap; on a 10 MHz channel every OFDM timing runs at
half clock (twice as long), with the half-rate slot/SIFS values.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction

from .radiotap import PhyMode, PhyParams

FCS_BYTES = 4
SERVICE_BITS = 16
TAIL_BITS = 6
CW_MIN = 15

# Data bits per OFDM symbol for ONE spatial stream, index = MCS within a stream (0..9).
# 20 MHz: 52 data subcarriers, 40: 108, 80: 234, 160: 468. VHT MCS 9 at 20 MHz is only valid when
# N_SS * N_DBPS is an integer (3 streams), hence the Fraction.
_N_DBPS_PER_STREAM: dict[int, tuple[Fraction | None, ...]] = {
    20: tuple(Fraction(v) for v in (26, 52, 78, 104, 156, 208, 234, 260, 312)) + (Fraction(1040, 3),),
    40: tuple(Fraction(v) for v in (54, 108, 162, 216, 324, 432, 486, 540, 648, 720)),
    80: tuple(Fraction(v) for v in (117, 234, 351, 468, 702, 936, 1053, 1170, 1404, 1560)),
    160: tuple(Fraction(v) for v in (234, 468, 702, 936, 1404, 1872, 2106, 2340, 2808, 3120)),
}
_HT_MAX_RATE_MCS = 7

# Number of long training fields for a given number of space-time streams.
_N_LTF = {1: 1, 2: 2, 3: 4, 4: 4, 5: 6, 6: 6, 7: 8, 8: 8}

_T_LEGACY_PREAMBLE_US = 20.0      # L-STF 8 + L-LTF 8 + L-SIG 4
_T_HT_SIG_US = 8.0
_T_VHT_SIG_A_US = 8.0
_T_STF_US = 4.0
_T_LTF_US = 4.0
_T_VHT_SIG_B_US = 4.0
_T_SYM_US = 4.0
_T_SYM_SGI_US = 3.6


class PhyError(ValueError):
    pass


@dataclass(frozen=True)
class ChannelTiming:
    """Channel access timing for a channel width (802.11 OFDM full/half/quarter clock)."""

    width_mhz: int
    clock_scale: float     # multiplier for every OFDM duration (2.0 at 10 MHz)
    slot_s: float
    sifs_s: float

    @property
    def difs_s(self) -> float:
        return self.sifs_s + 2 * self.slot_s


_TIMING = {
    5: ChannelTiming(5, 4.0, 21e-6, 64e-6),
    10: ChannelTiming(10, 2.0, 13e-6, 32e-6),
    20: ChannelTiming(20, 1.0, 9e-6, 16e-6),
    40: ChannelTiming(40, 1.0, 9e-6, 16e-6),
    80: ChannelTiming(80, 1.0, 9e-6, 16e-6),
    160: ChannelTiming(160, 1.0, 9e-6, 16e-6),
}
CHANNEL_WIDTHS_MHZ = tuple(_TIMING)


def channel_timing(width_mhz: int) -> ChannelTiming:
    if width_mhz not in _TIMING:
        raise PhyError(f"unsupported channel width {width_mhz} MHz (supported: {CHANNEL_WIDTHS_MHZ})")
    return _TIMING[width_mhz]


def rate_table_width(phy: PhyParams, channel_width_mhz: int) -> int:
    """Subcarrier layout used by a frame: 20 MHz tables on 5/10 MHz channels (scaled clock)."""
    if channel_width_mhz < 20:
        if phy.bandwidth_mhz != 20:
            raise PhyError(f"{phy.bandwidth_mhz} MHz frame on a {channel_width_mhz} MHz channel")
        return 20
    if phy.bandwidth_mhz > channel_width_mhz:
        raise PhyError(f"{phy.bandwidth_mhz} MHz frame on a {channel_width_mhz} MHz channel")
    return phy.bandwidth_mhz


def data_bits_per_symbol(phy: PhyParams, table_width_mhz: int) -> int:
    if phy.mode is PhyMode.HT and phy.rate_mcs > _HT_MAX_RATE_MCS:
        raise PhyError(f"HT MCS {phy.mcs_index} is not an HT rate")
    if table_width_mhz not in _N_DBPS_PER_STREAM:
        raise PhyError(f"no rate table for {table_width_mhz} MHz")
    per_stream = _N_DBPS_PER_STREAM[table_width_mhz]
    if phy.rate_mcs >= len(per_stream):
        raise PhyError(f"MCS {phy.mcs_index} out of range")
    n_dbps = per_stream[phy.rate_mcs] * phy.nss
    if n_dbps.denominator != 1:
        raise PhyError(f"VHT MCS {phy.mcs_index} with {phy.nss} streams is invalid at {table_width_mhz} MHz")
    return int(n_dbps)


def space_time_streams(phy: PhyParams) -> int:
    """N_STS: STBC doubles single-stream HT (as wfb-ng uses it: stbc=1) and every VHT stream."""
    if not phy.stbc:
        return phy.nss
    return phy.nss + 1 if phy.mode is PhyMode.HT else 2 * phy.nss


def frame_airtime_s(phy: PhyParams, mpdu_bytes: int, channel_width_mhz: int) -> float:
    """Duration on air of one PPDU carrying `mpdu_bytes` (802.11 header + body + FCS)."""
    timing = channel_timing(channel_width_mhz)
    n_dbps = data_bits_per_symbol(phy, rate_table_width(phy, channel_width_mhz))
    n_sts = space_time_streams(phy)
    if n_sts not in _N_LTF:
        raise PhyError(f"{n_sts} space-time streams")
    ltf_us = _T_LTF_US * _N_LTF[n_sts]

    if phy.mode is PhyMode.HT:
        preamble_us = _T_LEGACY_PREAMBLE_US + _T_HT_SIG_US + _T_STF_US + ltf_us
    else:
        preamble_us = _T_LEGACY_PREAMBLE_US + _T_VHT_SIG_A_US + _T_STF_US + ltf_us + _T_VHT_SIG_B_US

    bits = SERVICE_BITS + 8 * mpdu_bytes + TAIL_BITS
    m_stbc = 2 if phy.stbc else 1
    n_sym = m_stbc * math.ceil(bits / (m_stbc * n_dbps))
    if phy.short_gi:
        # Short-GI symbols are padded to a whole number of 4 us long-GI symbols.
        data_us = _T_SYM_US * math.ceil(n_sym * _T_SYM_SGI_US / _T_SYM_US)
    else:
        data_us = _T_SYM_US * n_sym

    return (preamble_us + data_us) * timing.clock_scale * 1e-6


def channel_frequency_mhz(channel: int) -> int:
    """Centre frequency of an IEEE 802.11 channel number (2.4 GHz and 5 GHz bands)."""
    if 1 <= channel <= 13:
        return 2407 + 5 * channel
    if channel == 14:
        return 2484
    if 32 <= channel <= 177:
        return 5000 + 5 * channel
    raise PhyError(f"channel {channel} is not a 2.4/5 GHz 802.11 channel number")


def mean_access_overhead_s(channel_width_mhz: int) -> float:
    """DIFS + mean backoff of an uncontended access (used only for documentation/calibration)."""
    timing = channel_timing(channel_width_mhz)
    return timing.difs_s + timing.slot_s * CW_MIN / 2
