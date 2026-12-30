#!/usr/bin/env bash
# The browser tests of the local page: the tests named
# tests/test_ui_*_in_a_browser.py, which drive python/photonic_router/ui/page.html
# in a windowless Chrome against the server. They are the only tests that run
# the JavaScript of the page, and they are end-to-end tests, so the fast suite
# (pytest -m "not e2e") runs none of them.
#
# Usage: scripts/check_page.sh [--if-named]
#
#   (no flag)   Run them.
#   --if-named  Read file names from standard input, one a line, and run the
#               tests only when one of them is under python/photonic_router/ui/
#               (the page or the server behind it) or is one of these tests;
#               otherwise say so and pass.
#               The commit hook (scripts/hooks/pre-commit) gives the staged
#               files this way.
#
# A test that is skipped is a failure here. Without Chrome or Chromium, or
# without the optional extra `ui`, the tests would be skipped one by one and
# pytest would pass; this script says what is missing and fails instead. It
# opens no window: the tests start Chrome with --headless and a profile of
# their own.
#
# About 40 s for 45 tests (2026-12-30, beside another run).

set -euo pipefail
cd "${BASH_SOURCE[0]%/*}/.."

USAGE="usage: scripts/check_page.sh [--if-named]"
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--if-named" ) ]]; then
    echo "$USAGE" >&2
    exit 2
fi

if [[ "${1:-}" == "--if-named" ]]; then
    touched=""
    while IFS= read -r name; do
        if [[ "$name" == python/photonic_router/ui/* || "$name" == tests/test_ui_*_in_a_browser.py ]]; then
            touched="$name"
            break
        fi
    done
    if [[ -z "$touched" ]]; then
        echo "check_page: no file under python/photonic_router/ui/ and no browser test is named; the browser tests are not run."
        exit 0
    fi
    echo "check_page: $touched is named; the browser tests of the page run."
fi

chrome=""
for name in google-chrome google-chrome-stable chromium chromium-browser; do
    if command -v "$name" > /dev/null 2>&1; then
        chrome="$name"
        break
    fi
done
if [[ -z "$chrome" ]]; then
    echo "check_page: no Chrome or Chromium is installed (looked for google-chrome," >&2
    echo "            google-chrome-stable, chromium, chromium-browser on the search path)." >&2
    echo "            The browser tests of the page cannot run, and nothing else runs the" >&2
    echo "            JavaScript of python/photonic_router/ui/page.html. Install one and run again." >&2
    exit 1
fi

echo "== browser tests of the page =="
out="$(mktemp)"
trap 'rm -f "$out"' EXIT
code=0
BROWSER=/bin/true .venv/bin/python -m pytest -q -p no:cacheprovider -rs tests/test_ui_*_in_a_browser.py > "$out" 2>&1 || code=$?
tail -n 15 "$out"
if [[ "$code" != 0 ]]; then
    echo "check_page: the browser tests of the page fail." >&2
    exit "$code"
fi
if grep -q "^SKIPPED" "$out"; then
    echo "check_page: tests of the page were skipped (the lines SKIPPED above say why);" >&2
    echo "            a skipped test checks nothing, so this is a failure." >&2
    exit 1
fi
echo "check_page: the browser tests of the page pass."
