"""Radio profiles: receiver capabilities and link-budget figures of a simulated radio."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from importlib import resources
from typing import Any, Mapping

import yaml

from .config_reader import ConfigReader
from .radiotap import PhyMode, PhyParams

SENSITIVITY_PER = 0.1   # a profile's sensitivity_dbm is the receive level at this PER for sensitivity_ref_bytes


class Undecodable(Enum):
    """Why a receiver cannot demodulate a frame at all."""

    LDPC = "ldpc"
    VHT = "vht"
    BANDWIDTH = "bandwidth"
    STREAMS = "streams"
    MCS = "mcs"


@dataclass(frozen=True)
class RadioProfile:
    name: str
    description: str
    rx_chains: int
    max_nss: int
    max_bandwidth_mhz: int
    ldpc_rx: bool
    vht_rx: bool
    tx_power_dbm: float
    noise_floor_dbm: float
    sensitivity_dbm: tuple[float, ...]
    sensitivity_ref_bytes: int
    stream_penalty_db: float
    per_width_db: float
    ldpc_gain_db: float        # lower required SNR for LDPC-coded frames

    def undecodable_reason(self, phy: PhyParams) -> Undecodable | None:
        if phy.ldpc and not self.ldpc_rx:
            return Undecodable.LDPC
        if phy.mode is PhyMode.VHT and not self.vht_rx:
            return Undecodable.VHT
        if phy.bandwidth_mhz > self.max_bandwidth_mhz:
            return Undecodable.BANDWIDTH
        if phy.nss > min(self.max_nss, self.rx_chains):
            return Undecodable.STREAMS
        if phy.rate_mcs >= len(self.sensitivity_dbm):
            return Undecodable.MCS
        return None

    def noise_dbm(self, width_mhz: int) -> float:
        return self.noise_floor_dbm + 10 * math.log10(width_mhz / 20)

    def required_snr_db(self, phy: PhyParams) -> float:
        """SNR at the SENSITIVITY_PER point for sensitivity_ref_bytes (bandwidth-independent: noise
        scales with width)."""
        return (self.sensitivity_dbm[phy.rate_mcs] - self.noise_floor_dbm
                + self.stream_penalty_db * (phy.nss - 1)
                - (self.ldpc_gain_db if phy.ldpc else 0.0))

    def packet_error_rate(self, sinr_db: float, phy: PhyParams, mpdu_bytes: int) -> float:
        """Logistic waterfall in dB. Frame length shifts the curve instead of reshaping it: at the
        required SNR the PER is what independent bit errors give for this length,
        1 − (1 − SENSITIVITY_PER)^(bytes / sensitivity_ref_bytes), and the tail stays as steep as the
        reference curve's. (Scaling the probability instead fattens the tail for short frames: far below
        sensitivity a 4·10⁻⁶ success for 1000 bytes became ~3 % for 288 bytes.)"""
        per_at_required = 1.0 - (1.0 - SENSITIVITY_PER) ** (mpdu_bytes / self.sensitivity_ref_bytes)
        x = ((sinr_db - self.required_snr_db(phy)) / self.per_width_db
             + math.log((1.0 - per_at_required) / per_at_required))
        return 1.0 / (1.0 + math.exp(min(x, 700.0)))


def _profile_from_mapping(name: str, data: Mapping[str, Any], where: str) -> RadioProfile:
    r = ConfigReader(data, where)
    profile = RadioProfile(
        name=name,
        description=r.str("description"),
        rx_chains=r.int("rx_chains"),
        max_nss=r.int("max_nss"),
        max_bandwidth_mhz=r.int("max_bandwidth_mhz"),
        ldpc_rx=r.bool("ldpc_rx"),
        vht_rx=r.bool("vht_rx"),
        tx_power_dbm=r.float("tx_power_dbm"),
        noise_floor_dbm=r.float("noise_floor_dbm"),
        sensitivity_dbm=tuple(float(v) for v in r.list("sensitivity_dbm")),
        sensitivity_ref_bytes=r.int("sensitivity_ref_bytes"),
        stream_penalty_db=r.float("stream_penalty_db"),
        per_width_db=r.float("per_width_db"),
        ldpc_gain_db=r.float("ldpc_gain_db"),
    )
    r.done()
    if not 1 <= profile.rx_chains <= 4:
        raise ValueError(f"{where}: rx_chains must be 1..4 (wfb-ng RX_ANT_MAX)")
    if not profile.sensitivity_dbm:
        raise ValueError(f"{where}: sensitivity_dbm is empty")
    return profile


def load_profiles(extra: Mapping[str, Any] | None, where: str) -> dict[str, RadioProfile]:
    """Built-in profiles plus scenario-defined ones (a scenario may not redefine a built-in)."""
    builtin_text = resources.files(__package__).joinpath("radio_profiles.yaml").read_text(encoding="utf-8")
    builtin = yaml.safe_load(builtin_text)
    profiles = {name: _profile_from_mapping(name, data, f"radio_profiles.yaml:{name}")
                for name, data in builtin.items()}
    for name, data in (extra or {}).items():
        if name in profiles:
            raise ValueError(f"{where}: radio profile {name!r} redefines a built-in profile")
        profiles[name] = _profile_from_mapping(name, data, f"{where}:radio_profiles:{name}")
    return profiles
