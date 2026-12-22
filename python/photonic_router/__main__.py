"""`python -m photonic_router <command> ...`.

Four commands:

    python -m photonic_router route <benchmark> [flags]
    python -m photonic_router lengths <circuit> <gds file>
    python -m photonic_router connectivity <circuit> <gds file>
    python -m photonic_router ui [circuit] [--port N]

`route` is `photonic_router.cli.main` - see `python -m photonic_router route
--help` for the flags. `lengths` measures the length of every net of a
circuit in a written GDS file and compares each polygon with its path
(`verify.gds_lengths.report_net_lengths`). `connectivity` checks that the
file holds the circuit: every net joined, nets meeting only in a crossing
(`verify.gds_connectivity.report_connectivity`). `ui` serves the local
page (`ui.server.serve`; it needs the optional extra `ui`). Run
without a command, this prints the usage and exits with argparse's
usage-error status.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from gdsfactory.component import Component

from photonic_router import cli
from photonic_router.circuits import CircuitError
from photonic_router.verify.gds_connectivity import report_connectivity
from photonic_router.verify.gds_lengths import report_net_lengths

#: the packages the optional extra `ui` installs (`pyproject.toml`)
_PACKAGES_OF_THE_PAGE = ("starlette", "uvicorn")


def _build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m photonic_router",
        description="Photonic router entry point.",
    )
    commands = parser.add_subparsers(
        dest="command", metavar="{route,lengths,connectivity,ui}", required=True
    )
    route = commands.add_parser(
        "route",
        add_help=False,
        help="Route a benchmark: python -m photonic_router route <benchmark> [flags].",
    )
    route.add_argument("flags", nargs="*", metavar="<benchmark> [flags]")
    lengths = commands.add_parser(
        "lengths",
        add_help=False,
        help="Measure the nets of a written GDS: python -m photonic_router lengths <circuit> <gds file>.",
    )
    lengths.add_argument("arguments", nargs="*", metavar="<circuit> <gds file>")
    connectivity = commands.add_parser(
        "connectivity",
        add_help=False,
        help="Check the circuit in a written GDS: python -m photonic_router connectivity <circuit> <gds file>.",
    )
    connectivity.add_argument("arguments", nargs="*", metavar="<circuit> <gds file>")
    page = commands.add_parser(
        "ui",
        add_help=False,
        help="Serve the local page: python -m photonic_router ui [circuit] [--port N].",
    )
    page.add_argument("arguments", nargs="*", metavar="[circuit] [--port N]")
    return parser


def _ui(argv: list[str]) -> int:
    """`ui [circuit] [--port N]`: serve the local page until the program is interrupted.

    2 and one line when the optional extra `ui` is not installed or the
    circuit cannot be read.
    """
    parser = argparse.ArgumentParser(
        prog="python -m photonic_router ui",
        description=(
            "Serve one local page on 127.0.0.1 that shows a circuit as it is placed. The "
            "address is printed with the token of the session; no browser is opened."
        ),
    )
    parser.add_argument(
        "circuit", nargs="?", help="a circuit to load first, as for `route`; the page can load one"
    )
    parser.add_argument(
        "--port", type=int, default=0, metavar="N", help="the port (default: a free one)"
    )
    args = parser.parse_args(argv)
    try:
        from photonic_router.ui import server  # the optional extra; see the module
    except ModuleNotFoundError as missing:
        if missing.name not in _PACKAGES_OF_THE_PAGE:
            raise  # not the optional extra: a defect of the installation, with its name
        parser.exit(
            2,
            f"ui: {missing.name} is not installed; the page needs the optional extra: "
            "pip install 'photonic-router-rs[ui]'\n",
        )
    try:
        server.serve(args.circuit, args.port)
    except CircuitError as unreadable:
        parser.exit(2, f"ui: {unreadable}\n")
    except KeyboardInterrupt:
        pass
    return 0


def _lengths(argv: list[str]) -> int:
    """`lengths <circuit> <gds file>`: 1 when a net was not measured or is not drawn as its path.

    0 otherwise. A file that cannot be read ends the command with 2 and
    one line.
    """
    parser = argparse.ArgumentParser(
        prog="python -m photonic_router lengths",
        description=(
            "Measure the length of every net of a circuit in a written GDS file: from "
            "the centre-line paths of the file, and from the polygon sides when it has "
            "none. The file is read as it is; no record of a routing run is used."
        ),
    )
    parser.add_argument("circuit", help="the circuit the file was routed from, as for `route`")
    parser.add_argument(
        "gds_file", type=Path, help="the written file, e.g. build/routed_<name>.gds"
    )
    args = parser.parse_args(argv)
    try:
        return report_net_lengths(args.circuit, args.gds_file)
    except ValueError as error:
        # a file that is no layout, or nets the measure cannot name: no result, like a usage error
        parser.exit(2, f"lengths: {error}\n")


def _connectivity(argv: list[str]) -> int:
    """`connectivity <circuit> <gds file>`: 1 when the file does not hold the circuit, else 0.

    A file that cannot be read ends the command with 2 and one line.
    """
    parser = argparse.ArgumentParser(
        prog="python -m photonic_router connectivity",
        description=(
            "Check that a written GDS file holds a circuit: every net joins its two ports, "
            "and two nets meet only in a crossing. The file is read as it is; no record of "
            "a routing run is used."
        ),
    )
    parser.add_argument("circuit", help="the circuit the file was routed from, as for `route`")
    parser.add_argument(
        "gds_file", type=Path, help="the written file, e.g. build/routed_<name>.gds"
    )
    args = parser.parse_args(argv)
    try:
        return report_connectivity(args.circuit, args.gds_file)
    except ValueError as error:
        parser.exit(2, f"connectivity: {error}\n")


def main(argv: list[str] | None = None) -> Component:
    """Dispatch a subcommand; every routing flag belongs to `cli.main`.

    `route` is dispatched before argparse looks at the rest of the line, so
    every flag - `--help` included - is the routing command's own.
    """
    argv = sys.argv[1:] if argv is None else list(argv)
    if argv and argv[0] == "route":
        return cli.main(argv[1:])
    if argv and argv[0] == "lengths":
        raise SystemExit(_lengths(argv[1:]))
    if argv and argv[0] == "connectivity":
        raise SystemExit(_connectivity(argv[1:]))
    if argv and argv[0] == "ui":
        raise SystemExit(_ui(argv[1:]))
    # No command, an unknown one, or `-h`: argparse prints the usage and exits
    # (status 0 for `-h`, 2 for a usage error).
    _build_arg_parser().parse_args(argv)
    raise SystemExit(2)


if __name__ == "__main__":
    cli.run_as_program(main)
