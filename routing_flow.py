"""Repository-root entry point: `python routing_flow.py <benchmark> [flags]`."""

from __future__ import annotations

import sys

from photonic_router.cli import main
from photonic_router.flow import RunNotInOrderError

if __name__ == "__main__":
    try:
        main()
    except RunNotInOrderError as not_in_order:
        # The SUMMARY line said `ok=no`; the exit code says it too, without
        # the traceback of an error that is none of the program.
        sys.stderr.write(f"error: {not_in_order}\n")
        raise SystemExit(1) from None
