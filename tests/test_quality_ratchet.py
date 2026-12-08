"""The quality ratchet of `docs/standards/CODING.md` section 8.

`scripts/quality_ratchet.py` measures how far the code is from the proposed
rules and compares the counts with `tests/baselines/quality_ratchet.json`.
These tests cover its decisions (what fails, what may be pinned) and its two
counters that are not a tool's output. The measurement itself runs in
`scripts/lint.sh` and CI, not here.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = REPO_ROOT / "scripts" / "quality_ratchet.py"


def _load_ratchet() -> ModuleType:
    spec = importlib.util.spec_from_file_location("quality_ratchet", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_equal_counts_pass() -> None:
    ratchet = _load_ratchet()

    assert ratchet.compare({"a": 3, "b": 0}, {"a": 3, "b": 0}) == ([], [])


def test_a_risen_count_is_reported_as_risen() -> None:
    ratchet = _load_ratchet()

    rose, fell = ratchet.compare({"a": 3}, {"a": 4})

    assert rose == ["a: 3 -> 4"]
    assert fell == []


def test_a_fallen_count_must_be_pinned_again() -> None:
    ratchet = _load_ratchet()

    rose, fell = ratchet.compare({"a": 3}, {"a": 2})

    assert rose == []
    assert fell == ["a: 3 -> 2"]


def test_a_measure_missing_on_one_side_fails() -> None:
    ratchet = _load_ratchet()

    rose, _fell = ratchet.compare({"a": 3}, {"a": 3, "b": 1})

    assert len(rose) == 1 and rose[0].startswith("b:")


def test_update_refuses_a_rise_that_is_not_named() -> None:
    ratchet = _load_ratchet()
    pinned = {"a": 3, "b": 5}
    measured = {"a": 4, "b": 4}

    assert ratchet.repin(pinned, measured, allow_rise=[]) == ["a: 3 -> 4"]
    assert ratchet.repin(pinned, measured, allow_rise=["a"]) == []


def test_private_imports_counts_underscore_names_but_not_the_extension(tmp_path: Path) -> None:
    ratchet = _load_ratchet()
    source = tmp_path / "module.py"
    source.write_text(
        "from __future__ import annotations\n"
        "from photonic_router import _rust\n"
        "from other import _helper, public, _second\n"
        "from third import __version__\n",
        encoding="utf-8",
    )

    assert ratchet.private_imports([source]) == 2


def test_names_only_tests_use_counts_what_no_code_names_twice(tmp_path: Path) -> None:
    ratchet = _load_ratchet()
    package = tmp_path / "python" / "package"
    package.mkdir(parents=True)
    (package / "module.py").write_text(
        "def used():\n    return 1\n\n\n"
        "def by_script():\n    return used()\n\n\n"
        "def only_a_test_calls_this():\n    return 2\n\n\n"
        "class Unused:\n    def __init__(self):\n        self.x = 1\n",
        encoding="utf-8",
    )
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    (scripts / "run.py").write_text("by_script()\n", encoding="utf-8")
    tests = tmp_path / "tests"
    tests.mkdir()
    (tests / "test_module.py").write_text("only_a_test_calls_this()\n", encoding="utf-8")

    assert ratchet.names_only_tests_use(package, [tmp_path / "python", scripts]) == 2


def test_upward_imports_counts_only_imports_into_a_higher_layer(tmp_path: Path) -> None:
    ratchet = _load_ratchet()
    package = tmp_path / "photonic_router"
    (package / "records").mkdir(parents=True)
    (package / "routing").mkdir()
    (package / "records" / "types.py").write_text(
        "from photonic_router.routing.session import run\n"  # up: counts
        "from photonic_router.config import RoutingConfig\n"  # same layer
        "from photonic_router.static_obstacle_builder import GridSpec\n",  # not judged
        encoding="utf-8",
    )
    (package / "routing" / "session.py").write_text(
        "from photonic_router.records.types import Job\n"  # down
        "from photonic_router.flow_options import FlowOptions\n"  # up: counts
        "from photonic_router import cli\n",  # up: counts
        encoding="utf-8",
    )

    assert ratchet.upward_imports(package) == 3


def test_rust_exceptions_counts_allow_and_expect(tmp_path: Path) -> None:
    ratchet = _load_ratchet()
    (tmp_path / "lib.rs").write_text(
        "#[allow(clippy::too_many_arguments)]\n"
        '#[expect(clippy::too_many_lines, reason = "one case analysis")]\n'
        "#[allow(dead_code)]\n",
        encoding="utf-8",
    )

    assert ratchet.rust_exceptions(tmp_path) == 2


def test_rust_fields_without_use_counts_write_only_and_read_only_fields(tmp_path: Path) -> None:
    (tmp_path / "lib.rs").write_text(
        "pub struct Router {\n"
        "    /// read and written\n"
        "    pub cells: Vec<u32>,\n"
        "    pub shadow: Vec<u32>,\n"
        "    pub never_set: u32,\n"
        "    pub total: u32,\n"
        "}\n"
        "impl Router {\n"
        "    fn new() -> Self {\n"
        "        Self { cells: Vec::new(), shadow: Vec::new(), ..Default::default() }\n"
        "    }\n"
        "    fn add(&mut self, cell: u32) {\n"
        "        self.cells.push(cell);\n"
        "        self.shadow.push(cell); // self.shadow.len() in a comment is no read\n"
        "        self.total += 1;\n"
        "    }\n"
        "    fn report(&self) -> (usize, u32, u32) {\n"
        "        (self.cells.len(), self.never_set, self.total)\n"
        "    }\n"
        "}\n",
        encoding="utf-8",
    )
    # `shadow` is only written, `never_set` only read
    assert _load_ratchet().rust_fields_without_use(tmp_path, (tmp_path,)) == 2


def test_python_exceptions_counts_only_the_limit_rules(tmp_path: Path) -> None:
    ratchet = _load_ratchet()
    source = tmp_path / "module.py"
    source.write_text(
        "import os  # noqa: F401\n"
        "def f(a, b, c, d, e, f, g, h):  # noqa: PLR0913, C901 (binding signature)\n"
        "    return a\n",
        encoding="utf-8",
    )

    assert ratchet.python_exceptions([source]) == 2


def test_the_pin_names_every_tool_rule_of_the_script() -> None:
    ratchet = _load_ratchet()
    pinned = json.loads(ratchet.PIN_PATH.read_text(encoding="utf-8"))

    assert {f"ruff_{code}" for code in ratchet.RUFF_RULES} <= pinned.keys()
    assert {f"rust_{lint.rsplit(':', 1)[-1]}" for lint in ratchet.RUST_LINTS} <= pinned.keys()


def test_an_untyped_dictionary_is_counted_in_each_of_its_spellings(tmp_path: Path) -> None:
    """A planted violation raises the measure; a `Mapping` is not a way around rule 4.3."""
    ratchet = _load_ratchet()
    source = tmp_path / "module.py"
    source.write_text(
        "def a(x: dict[str, object]) -> dict[str, Any]: ...\n"
        "def b(x: Mapping[str, object]) -> Mapping[str, Any]: ...\n"
        "def c(x: MutableMapping[str, Any]) -> dict[str, int]: ...\n"
        "def d(x: Mapping[str, float]) -> Record: ...\n",
        encoding="utf-8",
    )

    assert ratchet.untyped_dict_annotations([source]) == 5


def test_a_fallback_no_pin_and_no_test_names_is_counted(tmp_path: Path) -> None:
    """A planted violation of rule 3.8: three fallbacks, one taken by the pin, one by a test."""
    ratchet = _load_ratchet()
    registry = tmp_path / "fallbacks.py"
    registry.write_text(
        'FALLBACKS: dict[str, str] = {"a.pinned": "x", "a.tested": "y", "a.never": "z"}\n',
        encoding="utf-8",
    )
    pin = tmp_path / "logic_findings.json"
    pin.write_text('{"bench": {"discover": {"fallback.a.pinned": 2}}}', encoding="utf-8")
    tests = tmp_path / "tests"
    tests.mkdir()
    (tests / "test_x.py").write_text('assert taken() == {"a.tested": 1}\n', encoding="utf-8")

    assert ratchet.fallbacks_never_taken(registry, pin, tests) == 1
    (tests / "test_x.py").write_text("", encoding="utf-8")
    assert ratchet.fallbacks_never_taken(registry, pin, tests) == 2


def test_the_fields_of_the_named_class_are_counted(tmp_path: Path) -> None:
    """A planted violation of rule 3.2: a field more in the class raises the count."""
    ratchet = _load_ratchet()
    source = tmp_path / "state.py"
    source.write_text(
        "class Other:\n    x: int\n\n"
        "class SessionState:\n    a: int\n    b: str = ''\n    c = 3\n\n    def f(self) -> None: ...\n",
        encoding="utf-8",
    )

    assert ratchet.class_field_count(source, "SessionState") == 2
    source.write_text(source.read_text(encoding="utf-8").replace("    c = 3", "    c: int = 3"))
    assert ratchet.class_field_count(source, "SessionState") == 3


def test_a_workspace_allow_that_the_standard_calls_debt_is_counted(tmp_path: Path) -> None:
    """A planted violation of rule 5.2: only the named allows count, and only when allowed."""
    ratchet = _load_ratchet()
    manifest = tmp_path / "Cargo.toml"
    manifest.write_text(
        '[workspace.lints.clippy]\ntoo_many_arguments = "allow"\ntype_complexity = "warn"\n'
        'unwrap_used = "allow"\n# type_complexity = "allow"\n',
        encoding="utf-8",
    )

    assert ratchet.workspace_debt_allows(manifest) == 1
    manifest.write_text(manifest.read_text(encoding="utf-8").replace('"warn"', '"allow"'))
    assert ratchet.workspace_debt_allows(manifest) == 2


def test_a_function_over_the_complexity_limit_is_counted(tmp_path: Path) -> None:
    """A planted violation of rule 4.5: ruff counts the function with eleven branches."""
    ratchet = _load_ratchet()
    package = tmp_path / "package"
    package.mkdir()
    branches = "".join(f"    if x == {n}:\n        return {n}\n" for n in range(11))
    (package / "simple.py").write_text("def f(x):\n    return x\n", encoding="utf-8")
    (package / "branchy.py").write_text(f"def g(x):\n{branches}    return -1\n", encoding="utf-8")

    assert ratchet.ruff_counts(package) == {"ruff_C901": 1}


def test_an_undocumented_item_and_a_long_function_of_the_kernel_are_counted(
    tmp_path: Path,
) -> None:
    """Planted violations of rules 5.4 and 5.5: clippy counts each in a crate of its own."""
    ratchet = _load_ratchet()
    manifest = tmp_path / "Cargo.toml"
    manifest.write_text(
        '[package]\nname = "planted"\nversion = "0.0.0"\nedition = "2021"\n[workspace]\n',
        encoding="utf-8",
    )
    source = tmp_path / "src" / "lib.rs"
    source.parent.mkdir()
    clean = "//! A crate.\n\n/// Documented.\npub fn short() -> u32 {\n    1\n}\n"
    source.write_text(clean, encoding="utf-8")

    assert ratchet.rust_lint_counts(manifest) == {
        "rust_missing_docs": 0,
        "rust_too_many_lines": 0,
    }

    statements = "".join(f"    total += {n};\n" for n in range(121))
    long_function = f"/// Documented.\npub fn long() -> u32 {{\n    let mut total = 0;\n{statements}    total\n}}\n"
    source.write_text(clean + "pub fn undocumented() {}\n" + long_function, encoding="utf-8")

    assert ratchet.rust_lint_counts(manifest) == {
        "rust_missing_docs": 1,
        "rust_too_many_lines": 1,
    }
