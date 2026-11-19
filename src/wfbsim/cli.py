"""Command line: `wfbsim run|plan|keygen`."""

from __future__ import annotations

import argparse
import asyncio
import logging
import subprocess
import sys
import time
from pathlib import Path

from .config_reader import ConfigError
from .phy import PhyError
from .runner import Simulation, prepare
from .scenario import load_scenario
from .stations import StationError, WfbEnvironment


def _default_run_dir(scenario_path: Path) -> Path:
    return Path("runs") / f"{scenario_path.stem}-{time.strftime('%Y%m%d-%H%M%S')}"


def _cmd_run(args: argparse.Namespace) -> int:
    scenario = load_scenario(args.scenario)
    prepared = prepare(scenario, args.run_dir or _default_run_dir(args.scenario))
    logging.getLogger("wfbsim").info("\n%s", prepared.describe(scenario))
    return asyncio.run(Simulation(scenario, prepared, args.duration).run())


def _cmd_plan(args: argparse.Namespace) -> int:
    scenario = load_scenario(args.scenario)
    prepared = prepare(scenario, args.run_dir or _default_run_dir(args.scenario))
    print(prepared.describe(scenario))
    return 0


def _cmd_keygen(args: argparse.Namespace) -> int:
    """Generate one wfb-ng key pair (drone.key + gs.key) in a new directory."""
    env = WfbEnvironment.current()
    args.directory.mkdir(parents=True, exist_ok=False)
    subprocess.run([str(env.bin_dir / "wfb_keygen")], cwd=args.directory, check=True)
    return 0


def _cmd_calibrate(args: argparse.Namespace) -> int:
    from .calibrate import describe, run_calibration

    for nodes in args.nodes:
        print(describe(run_calibration(nodes, args.seconds)))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="wfbsim", description="Run real wfb-ng over a simulated radio medium.")
    parser.add_argument("-v", "--verbose", action="store_true", help="debug logging")
    sub = parser.add_subparsers(dest="command", required=True)

    run = sub.add_parser("run", help="run a scenario")
    run.add_argument("scenario", type=Path)
    run.add_argument("--run-dir", type=Path, help="output directory (default: runs/<scenario>-<time>)")
    run.add_argument("--duration", type=float, help="stop after this many seconds (default: until Ctrl-C)")
    run.set_defaults(func=_cmd_run)

    plan = sub.add_parser("plan", help="write station configs, resolve bindings with wfb-ng, print the plan")
    plan.add_argument("scenario", type=Path)
    plan.add_argument("--run-dir", type=Path)
    plan.set_defaults(func=_cmd_plan)

    keygen = sub.add_parser("keygen", help="generate a wfb-ng key pair into a new directory")
    keygen.add_argument("directory", type=Path)
    keygen.set_defaults(func=_cmd_keygen)

    calibrate = sub.add_parser("calibrate", help="check the medium's access model in virtual time (no wfb-ng)")
    calibrate.add_argument("--nodes", type=int, nargs="+", default=[1, 2, 4, 8])
    calibrate.add_argument("--seconds", type=float, default=5.0)
    calibrate.set_defaults(func=_cmd_calibrate)

    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-5s %(name)s: %(message)s", stream=sys.stderr)
    try:
        return args.func(args)
    except (ConfigError, PhyError, StationError) as exc:
        # Invalid scenario or a station configuration wfb-ng rejects: a user error, not a crash.
        print(f"wfbsim: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
