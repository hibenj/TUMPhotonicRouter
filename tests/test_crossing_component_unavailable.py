"""A run with crossings does not go on without a crossing component (B6-13).

And it does not replace the active PDK to get one: the generic PDK is
activated only when no PDK is active.
"""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import gdsfactory as gf
import gdsfactory.pdk as gf_pdk
import pytest
from gdsfactory.gpdk import get_generic_pdk
from photonic_router import cli
from photonic_router.circuit_error import CircuitError, CrossingNotInPdkError
from photonic_router.crossings import crossing_components as components
from photonic_router.crossings.crossing_plan_record import resolve_crossing_half_size_cells
from photonic_router.records.crossing_plan_info import CrossingPlanInfo
from photonic_router.run_result import RunEnd, end_of_error


def _no_crossing(*_args: object, **_kwargs: object) -> gf.Component:
    raise ValueError("no crossing in this PDK")


def test_a_crossing_component_that_cannot_be_built_is_an_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        components.crossing_component_bbox_size_um()


def test_the_half_size_is_not_zero_for_a_missing_component(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        resolve_crossing_half_size_cells(
            requested_half_size_cells=0,
            enable_crossings=True,
            grid_size_um=2.0,
            clearance_um=0.0,
        )


def test_a_given_half_size_needs_no_component(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    half_size, info = resolve_crossing_half_size_cells(
        requested_half_size_cells=3,
        enable_crossings=True,
        grid_size_um=2.0,
        clearance_um=0.0,
    )

    assert half_size == 3
    assert info["derived_from_component"] is False


def test_the_realization_does_not_go_on_without_a_component(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)
    info = CrossingPlanInfo.from_dict({"enabled": True, "realized_intersections": []})

    with pytest.raises(RuntimeError, match=r"the crossing component cannot be built"):
        components.place_realized_crossing_components(gf.Component("no_component"), info)


def test_a_component_without_a_box_is_refused_by_the_plan_and_by_the_realization(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(components, "_bbox_size_um", lambda _component: None)
    info = CrossingPlanInfo.from_dict({"enabled": True, "realized_intersections": []})

    with pytest.raises(RuntimeError, match=r"has no usable bounding box"):
        components.crossing_component_bbox_size_um()
    with pytest.raises(RuntimeError, match=r"has no usable bounding box"):
        components.place_realized_crossing_components(gf.Component("no_box"), info)


@pytest.fixture
def generic_pdk_afterwards() -> Iterator[None]:
    """Leave the generic PDK active when the test ends, whatever it activated."""
    try:
        yield
    finally:
        get_generic_pdk().activate(force=True)


def _pdk_without_a_crossing() -> gf.Pdk:
    """A PDK with the generic layers and cross sections and no cell `crossing`.

    With the generic layers, activating it leaves the layers of the one
    global layout as they are, so cells other tests built stay valid.
    """
    generic = get_generic_pdk()
    return gf.Pdk(
        name="without_a_crossing",
        cells={"straight": gf.components.straight},
        cross_sections=dict(generic.cross_sections),
        layers=generic.layers,
    )


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_an_active_pdk_that_builds_no_crossing_is_named_and_stays_active(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # `gf.components.crossing` is a function and a built cell is cached, so
    # the failure of a PDK that lacks a layer is stood in for by the error
    # gdsfactory raises then.
    pdk = _pdk_without_a_crossing()
    pdk.activate()
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError) as raised:
        components.crossing_component_bbox_size_um()

    message = str(raised.value)
    assert "the crossing component cannot be built" in message
    assert "'without_a_crossing'" in message
    assert "no crossing in this PDK" in message
    assert "--crossings false" in message
    assert gf.get_active_pdk() is pdk


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_the_generic_pdk_that_builds_no_crossing_is_named_too(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    generic = get_generic_pdk()
    generic.activate()
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"cannot be built with the active PDK 'generic'"):
        components.crossing_component_bbox_size_um()

    assert gf.get_active_pdk() is generic


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_with_the_generic_pdk_active_a_crossing_is_built() -> None:
    generic = get_generic_pdk()
    generic.activate()

    name, width_um, height_um = components.crossing_component_bbox_size_um()

    assert name == gf.components.crossing().name
    assert width_um > 0.0
    assert height_um > 0.0
    assert gf.get_active_pdk() is generic


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_without_an_active_pdk_the_generic_one_is_activated(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    build = gf.components.crossing

    def crossing_first_built_now() -> gf.Component:
        # A cell built before comes from gdsfactory's cache without a look at
        # the PDK; a first build asks for the active PDK, as this does.
        gf.get_active_pdk()
        return build()

    monkeypatch.setattr(gf.components, "crossing", crossing_first_built_now)
    gf_pdk._ACTIVE_PDK = None
    assert components._active_pdk_name() is None

    name, width_um, height_um = components.crossing_component_bbox_size_um()

    assert name
    assert width_um > 0.0
    assert height_um > 0.0
    assert gf.get_active_pdk() is get_generic_pdk()


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_a_pdk_without_a_crossing_is_the_circuits_error_and_a_runtime_error_as_before(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _pdk_without_a_crossing().activate()
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(CrossingNotInPdkError) as raised:
        components.crossing_component_bbox_size_um()

    assert isinstance(raised.value, CircuitError)
    assert isinstance(raised.value, RuntimeError)
    assert end_of_error(raised.value) is RunEnd.WRONG_INPUT


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_the_sentence_does_not_carry_the_list_of_every_layer(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def no_layer(*_args: object, **_kwargs: object) -> gf.Component:
        raise ValueError("'SLAB150' not in PDK 'other' OrderedDict({" + "'WG': 1, " * 200 + "})")

    _pdk_without_a_crossing().activate()
    monkeypatch.setattr(gf.components, "crossing", no_layer)

    with pytest.raises(CrossingNotInPdkError) as raised:
        components.crossing_component_bbox_size_um()

    message = str(raised.value)
    assert "'SLAB150' not in PDK 'other'" in message
    assert " .... Run with `--crossings false`" in message
    assert len(message) < 420


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_no_pdk_active_and_a_generic_one_without_a_crossing_stays_a_defect(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # no PDK of a circuit is at fault then: gdsfactory's own PDK cannot build its own component
    monkeypatch.setattr(components, "_active_pdk_name", lambda: None)
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(RuntimeError, match=r"active PDK 'generic'") as raised:
        components.crossing_component_bbox_size_um()

    assert not isinstance(raised.value, CircuitError)
    assert end_of_error(raised.value) is RunEnd.DEFECT


@pytest.mark.usefixtures("generic_pdk_afterwards")
def test_a_run_with_such_a_pdk_ends_the_program_with_one_line_and_exit_code_2(
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(gf.components, "crossing", _no_crossing)

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(
            lambda: cli.main(["heater_single", "--output-dir", str(tmp_path / "build")])
        )

    assert ended.value.code == cli.EXIT_WRONG_INPUT == 2
    error = capsys.readouterr().err
    assert "Traceback" not in error and "internal error" not in error
    lines = [line for line in error.splitlines() if line.startswith("error: ")]
    assert len(lines) == 1
    assert lines[0].startswith("error: the crossing component cannot be built with the active PDK")
    assert "--crossings false" in lines[0]
