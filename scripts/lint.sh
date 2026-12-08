#!/usr/bin/env bash
# Run every lint/format check this repository uses, the same way locally
# and in CI. This is a plain script rather than a task-runner framework like
# `nox` because this repository does not use one anywhere else: every other
# validation command here is already a plain, direct command.
#
# Usage: scripts/lint.sh [--fix]
#   --fix   Apply ruff's and clippy's safe auto-fixes instead of only
#           checking. The fixes touch routing code, so re-run the
#           project's tests and benchmarks afterward; this script does
#           not do that for you.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

FIX=0
if [[ "${1:-}" == "--fix" ]]; then
    FIX=1
fi

echo "== ruff format =="
if [[ "$FIX" == 1 ]]; then
    .venv/bin/python -m ruff format .
else
    .venv/bin/python -m ruff format --check .
fi

echo "== ruff check =="
if [[ "$FIX" == 1 ]]; then
    .venv/bin/python -m ruff check --fix .
else
    .venv/bin/python -m ruff check .
fi

echo "== generated files =="
.venv/bin/python scripts/generate_config_reference.py --check
.venv/bin/python scripts/generate_rust_stubs.py --check
.venv/bin/python scripts/changelog.py --check

echo "== mypy =="
.venv/bin/python -m mypy

# The counts of docs/standards/CODING.md section 8 may only fall.
echo "== quality ratchet =="
.venv/bin/python scripts/quality_ratchet.py

echo "== cargo fmt =="
if [[ "$FIX" == 1 ]]; then
    cargo fmt --all
else
    cargo fmt --all -- --check
fi

echo "== cargo clippy =="
if [[ "$FIX" == 1 ]]; then
    PYO3_PYTHON="$PWD/.venv/bin/python" \
        cargo clippy --fix --workspace --all-targets --allow-dirty
else
    PYO3_PYTHON="$PWD/.venv/bin/python" \
        cargo clippy --workspace --all-targets -- -D warnings
fi

# The generated reference of the kernel builds without a warning: no link
# of a doc comment points at nothing or at a private item.
echo "== cargo doc =="
PYO3_PYTHON="$PWD/.venv/bin/python" RUSTDOCFLAGS="-D warnings" \
    cargo doc --no-deps --workspace --quiet

echo "All checks passed."
