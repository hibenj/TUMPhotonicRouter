#!/bin/bash
# An installation without the checkout: build the wheel, install it into a
# fresh virtual environment in a temporary folder, and route a small circuit
# of one's own from an empty directory, with an empty environment, from the
# command line and from Python. Exit 0
# only when the run says `ok=yes`, the routed GDS is written and nothing was
# written beside the installed files. Needs the network (the dependencies
# come from PyPI) and the Rust toolchain; about two minutes.
#   KEEP=1  keeps the temporary folder and prints its path.
#
# The check itself is scripts/check_installation.py, which runs on every
# platform a wheel is built for; this calls it with the interpreter of the
# checkout. Arguments are passed on (--wheel FILE takes a built wheel).
set -eu
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${PYTHON:-$R/.venv/bin/python}" "$R/scripts/check_installation.py" "$@"
