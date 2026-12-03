"""Every statement of the logic harness is named by a test of `tests/logic/`.

Rule 6.7 of `docs/standards/CODING.md` asks that each statement has a test
that builds a wrong product and expects the statement. Whether a test does
that cannot be read from its text; that a statement is named by no test at
all can, and this is what is held here, for the statements whose name is
written out where the finding is made. A few names are put together at run
time (the two prefixes of the matching checks, the electrical checks, the
checks of a route); they are not seen.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CHECKS = REPO / "python" / "photonic_router" / "logic_checks"
#: a check is written as a string `"<stage>.<name>"` where the finding is made
STATEMENT = re.compile(r'Finding\(\s*"([a-z_]+\.[a-z0-9_]+)"')


def _statements() -> dict[str, str]:
    """Statement to the module that makes it."""
    return {
        name: path.name
        for path in sorted(CHECKS.glob("*.py"))
        for name in STATEMENT.findall(path.read_text(encoding="utf-8"))
    }


def test_the_statements_are_found() -> None:
    statements = _statements()

    assert len(statements) > 90
    assert "reading.link_to_itself" in statements
    assert "obstacle_map.die_misses_design" in statements


def test_every_statement_is_named_by_a_test() -> None:
    tests = "\n".join(
        path.read_text(encoding="utf-8")
        for path in sorted(Path(__file__).parent.glob("test_*.py"))
        if path.name != Path(__file__).name
    )

    unnamed = sorted(
        f"{name} ({module})" for name, module in _statements().items() if name not in tests
    )

    assert unnamed == []
