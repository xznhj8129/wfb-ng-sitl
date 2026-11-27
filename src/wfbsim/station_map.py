"""Print a station's cluster bindings exactly as wfb-ng computes them (CONTRACT.md §2.4).

Run as `python -m wfbsim.station_map PROFILE...` with WIFIBROADCAST_CFG pointing at the station's
effective config. wfb-ng parses its configuration into a module-global at import time, hence one
subprocess per station. Output: JSON on stdout, {node_ip: {service_key: binding}}.
"""

from __future__ import annotations

import json
import sys


def main() -> None:
    from wfb_ng.cluster import parse_cluster_services

    # wfb-server sorts --profiles before it allocates ports (wfb_ng/server.py, main); the bindings
    # match the running server only in that order (with 10+ profiles 'x10' sorts before 'x2').
    _services, cluster_nodes = parse_cluster_services(sorted(sys.argv[1:]))
    out = {
        node_ip: {
            service_key: {
                "wlans": list(binding["wlans"]),
                "link_id": binding["link_id"],
                "stream_rx": binding["stream_rx"],
                "stream_tx": binding["stream_tx"],
                "tx_port_base": binding["tx_port_base"],
                "rx_fwd": list(binding["rx_fwd"]),
            }
            for service_key, binding in services.items()
        }
        for node_ip, services in cluster_nodes.items()
    }
    json.dump(out, sys.stdout)


if __name__ == "__main__":
    main()
