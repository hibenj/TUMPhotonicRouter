#!/bin/bash
# Test baseline check. Runs the Rust library
# tests and the Python suite and compares against the pinned baseline in
# tests/baselines/test_baseline.txt (Rust pass count, Python pass count, and the
# sorted list of Python failures, which is empty).
# Exit 0 only when the Rust suite has no failures, the Python list of failed
# and errored tests equals the pinned one, and neither pass count is below
# the pinned one. The pinned count is a lower bound: a change that adds tests
# need not touch the pin, so two pull requests that add tests do not meet in
# one line of it; a change that removes tests lowers it and says why. What
# the bound does not see: tests that disappear in a change that adds as many.
# Run from the repository root with the kernel built.
# A run that does not pass prints the lines of the failed tests with their
# reasons and keeps its logs; the directory is named in the last line.
#   TEST_BASELINE_UPDATE=1  rewrites the pinned file from this run instead.
set -u
R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$R" || exit 1
export PYO3_PYTHON="${PYO3_PYTHON:-$R/.venv/bin/python}"
pin="$R/tests/baselines/test_baseline.txt"
tmp="$(mktemp -d "${TMPDIR:-/tmp}/test_baseline_XXXX")"
# Both workspace crates' library tests (router-core without Python, router-py
# with it); the counts are summed over their two "test result:" lines.
cargo test --release --workspace --lib > "$tmp/cargo.log" 2>&1
rust_line=$(grep -E "^test result:" "$tmp/cargo.log" | tr '\n' ' ')
rust_passed=$(grep -E "^test result:" "$tmp/cargo.log" | grep -o "[0-9]* passed" | grep -o "[0-9]*" | awk '{s += $1} END {print s + 0}')
rust_failed=$(grep -E "^test result:" "$tmp/cargo.log" | grep -o "[0-9]* failed" | grep -o "[0-9]*" | awk '{s += $1} END {print s + 0}')
.venv/bin/python -m pytest -q tests > "$tmp/pytest.log" 2>&1
py_summary=$(grep -E "^[0-9]+ (passed|failed)|^=+ .*(passed|failed).* =+$" "$tmp/pytest.log" | tail -1 | sed 's/=//g; s/^ *//; s/ *$//')
py_passed=$(echo "$py_summary" | grep -o "[0-9]* passed" | grep -o "[0-9]*")
grep -E "^(FAILED|ERROR) " "$tmp/pytest.log" | sed 's/ - .*//' | sort > "$tmp/failures.txt"
not_e2e_start=$(date +%s.%N)
.venv/bin/python -m pytest -q -m "not e2e" tests > "$tmp/pytest_not_e2e.log" 2>&1
not_e2e_end=$(date +%s.%N)
not_e2e_summary=$(grep -E "^[0-9]+ (passed|failed)|^=+ .*(passed|failed).* =+$" "$tmp/pytest_not_e2e.log" | tail -1 | sed 's/=//g; s/^ *//; s/ *$//')
not_e2e_seconds=$(awk -v a="$not_e2e_start" -v b="$not_e2e_end" 'BEGIN { printf "%.2f", b - a }')
{
  echo "rust_passed=$rust_passed"
  echo "python_passed=$py_passed"
  echo "python_failures:"
  cat "$tmp/failures.txt"
} > "$tmp/current.txt"
if [ "${TEST_BASELINE_UPDATE:-0}" = 1 ]; then
  mkdir -p "$(dirname "$pin")"; cp "$tmp/current.txt" "$pin"; echo "pinned:"; cat "$pin"; rm -rf "$tmp"; exit 0
fi
echo "rust: $rust_line"
echo "python: $py_summary"
echo "python (-m 'not e2e'): $not_e2e_summary [wall clock: ${not_e2e_seconds}s]"
rc=0
[ "${rust_failed:-0}" = 0 ] || { echo "RUST FAILURES"; rc=1; }
if ! diff <(sed -n '/^python_failures:/,$p' "$pin") <(sed -n '/^python_failures:/,$p' "$tmp/current.txt"); then echo "PYTHON FAILURE LIST DIFFERS FROM BASELINE"; rc=1; fi
pinned_rust=$(grep "^rust_passed=" "$pin" | cut -d= -f2); pinned_py=$(grep "^python_passed=" "$pin" | cut -d= -f2)
[ "${rust_passed:-0}" -ge "$pinned_rust" ] || { echo "rust pass count is $rust_passed, below the pinned $pinned_rust (re-pin with TEST_BASELINE_UPDATE=1 when tests were removed on purpose)"; rc=1; }
[ "${py_passed:-0}" -ge "$pinned_py" ] || { echo "python pass count is ${py_passed:-none}, below the pinned $pinned_py (re-pin with TEST_BASELINE_UPDATE=1 when tests were removed on purpose)"; rc=1; }
if ! awk -v s="$not_e2e_seconds" 'BEGIN { exit !(s < 60) }'; then
  echo "'-m not e2e' run took ${not_e2e_seconds}s, must be under 60s"; rc=1
fi
[ $rc = 0 ] && echo "test baseline: OK (rust $rust_passed of at least $pinned_rust, python $py_passed of at least $pinned_py, failures as pinned, not-e2e ${not_e2e_seconds}s)"
if [ $rc = 0 ]; then
  rm -rf "$tmp"
else
  # A run that fails says why: a failure that does not come again is otherwise lost with the log.
  grep -E "^(FAILED|ERROR) " "$tmp/pytest.log" "$tmp/pytest_not_e2e.log" | sed 's|^.*/pytest|pytest|'
  echo "the logs of this run are kept in $tmp (cargo.log, pytest.log, pytest_not_e2e.log)"
fi
exit $rc
