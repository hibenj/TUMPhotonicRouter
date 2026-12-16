"""What the flow hands to the checks of the written file (`flow.check_written_gds`).

The check of the circuit must get the circuit as the run was given it,
not the design a stage made of it and not a record of the routing; and
the debug stop of the run, which turns that check off. The routing is a
fake and the step is replaced by one that keeps what it was handed.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest
from gdsfactory.component import Component
from gdsfactory.schematic import Schematic
from photonic_router import flow as routing_flow
from photonic_router import flow_optical
from photonic_router.flow_gds_check import WrittenGdsChecks
from photonic_router.records.route_types import RouteRustPipelineResult, RustRouteDebugArtifacts

from tests.fixtures.circuits import circuit_of
from tests.fixtures.flows import NOT_VERIFIED, leave_out_of_the_verdict, run_flow
from tests.fixtures.path_length import FakeLayout, schematic_from_links


def _handed_to_the_step(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, **names: object
) -> tuple[Schematic, Schematic, dict]:
    """Run the flow on a fake routing: the given circuit, the design a stage made of it,
    and what the step of the checks was called with."""
    monkeypatch.chdir(tmp_path)
    given = schematic_from_links(["src0", "gate0"], {"n0": {"src0,o1": "gate0,i0"}})
    of_a_stage = schematic_from_links(["src0", "gate0"], {"n0": {"src0,o1": "gate0,i0"}})
    monkeypatch.setattr(
        routing_flow,
        "read_circuit",
        lambda _: circuit_of(given, node_types={"src0": "input", "gate0": "gate"}),
    )
    monkeypatch.setattr(routing_flow, "layout_from_schematic", lambda _: FakeLayout())
    leave_out_of_the_verdict(monkeypatch, NOT_VERIFIED)  # the fake routing below verifies nothing
    setup = routing_flow._crossing_setup
    # a stage before the search replaces the design, as the pre-placed grids do
    monkeypatch.setattr(
        routing_flow,
        "_crossing_setup",
        lambda *args, **kwargs: replace(setup(*args, **kwargs), schematic=of_a_stage),
    )
    monkeypatch.setattr(
        flow_optical,
        "route_match_and_realize",
        lambda *_args, **_kwargs: RouteRustPipelineResult(
            routed_layout=Component(),  # a name of its own in each test
            debug_artifacts=RustRouteDebugArtifacts(
                obstacle_svg=None, route_svgs=[], realization_grid_spec=None
            ),
        ),
    )
    handed: dict = {}

    def keep(**step: object) -> WrittenGdsChecks:
        handed.update(step)
        return WrittenGdsChecks()

    monkeypatch.setattr(routing_flow, "check_written_gds", keep)
    run_flow("DUMMY", **names)
    return given, of_a_stage, handed


def test_the_check_of_the_circuit_gets_the_circuit_as_given_and_not_the_design_of_a_stage(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    given, of_a_stage, handed = _handed_to_the_step(monkeypatch, tmp_path)

    assert handed["given"] is given
    assert handed["schematic"] is of_a_stage
    assert handed["written"].path == Path("build") / "routed_DUMMY.gds"
    assert handed["written"].debug_stop_after_route_index is None


def test_the_debug_stop_of_the_run_reaches_the_step(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    _given, _of_a_stage, handed = _handed_to_the_step(
        monkeypatch, tmp_path, debug_stop_after_route_index=5
    )

    assert handed["written"].debug_stop_after_route_index == 5
