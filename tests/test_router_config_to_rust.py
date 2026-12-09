"""The kernel's configuration crosses to the binding unchanged: the round
trip of `RouterConfig().to_rust`, the two forms of the net-name trace, the
one default written three times, and the fan-out access mode of the
configuration against the one of the options."""

from __future__ import annotations

from photonic_router.config import ALL_NETS, RouterConfig
from photonic_router.config_loading import build_config

from tests.fixtures.sessions import session_options


def test_router_config_default_to_rust_round_trips_defaults():
    import photonic_router._rust as rust_backend

    cfg = RouterConfig()
    rust_cfg = cfg.to_rust(rust_backend)
    assert rust_cfg.negotiation_budget_first == cfg.negotiation.budget_first
    assert rust_cfg.negotiation_budget_first_retry == cfg.negotiation.budget_first_retry
    assert rust_cfg.negotiation_budget_retry == cfg.negotiation.budget_retry
    assert rust_cfg.negotiation_crossing_free_unplanned == cfg.negotiation.crossing_free_unplanned
    assert rust_cfg.negotiation_disable_braid_repair == cfg.negotiation.disable_braid_repair
    assert (
        rust_cfg.negotiation_disable_source_column_widening
        == cfg.negotiation.disable_source_column_widening
    )
    assert (
        rust_cfg.negotiation_disable_post_ripup_guidance
        == cfg.negotiation.disable_post_ripup_guidance
    )
    assert rust_cfg.search_astar_timeout_ms == cfg.search.astar_timeout_ms
    assert rust_cfg.search_max_dense_states == cfg.search.max_dense_states
    assert (
        rust_cfg.search_long_straight_congestion_weight
        == cfg.search.long_straight_congestion_weight
    )
    assert rust_cfg.search_engine == cfg.search.engine == "astar"
    assert rust_cfg.diag_native_progress == cfg.diagnostics.native_progress
    assert (
        rust_cfg.diag_trace_crossing_candidate_max == cfg.diagnostics.trace_crossing_candidate_max
    )
    assert rust_cfg.diag_trace_endpoint_bump_nets is None
    assert rust_cfg.diag_trace_endpoint_bump_all_nets is False


def test_router_config_to_rust_encodes_all_nets_sentinel():
    import photonic_router._rust as rust_backend

    cfg = RouterConfig(
        diagnostics=RouterConfig().diagnostics.__class__(trace_endpoint_bump_nets=ALL_NETS)
    )
    rust_cfg = cfg.to_rust(rust_backend)
    assert rust_cfg.diag_trace_endpoint_bump_all_nets is True
    assert rust_cfg.diag_trace_endpoint_bump_nets is None


def test_router_config_to_rust_encodes_specific_net_names():
    import photonic_router._rust as rust_backend

    cfg = RouterConfig(
        diagnostics=RouterConfig().diagnostics.__class__(trace_endpoint_bump_nets=("n1", "n2"))
    )
    rust_cfg = cfg.to_rust(rust_backend)
    assert rust_cfg.diag_trace_endpoint_bump_all_nets is False
    assert rust_cfg.diag_trace_endpoint_bump_nets == ["n1", "n2"]


# --- one default, written three times ------------------------------------


def test_the_defaults_of_the_package_are_the_defaults_of_the_kernel():
    """A setting of the kernel has its default in `config.py`, in the binding
    and in the kernel (`config.rs`). The three must be the same value."""
    import photonic_router._rust as rust_backend

    assert RouterConfig().to_rust(rust_backend).equals_kernel_default()


def test_the_defaults_of_the_binding_are_the_defaults_of_the_kernel():
    import photonic_router._rust as rust_backend

    assert rust_backend.RouterConfig().equals_kernel_default()


def test_a_changed_setting_is_not_the_default_of_the_kernel():
    import photonic_router._rust as rust_backend

    changed = RouterConfig(negotiation=RouterConfig().negotiation.__class__(budget_first=123))
    assert not changed.to_rust(rust_backend).equals_kernel_default()


def test_the_fanout_access_mode_of_the_configuration_beats_the_one_of_the_options(monkeypatch):
    """The setting `fanout.fanout_access_mode` wins over the fan-out access
    mode of the session's options when it is set; unset, the options' one
    (or its default) is used."""
    import sys
    from pathlib import Path
    from types import SimpleNamespace

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
    from dataclasses import dataclass, field
    from typing import Any

    from gdsfactory.component import Component
    from gdsfactory.gpdk import get_generic_pdk
    from photonic_router.routing import session as routing_session
    from photonic_router.routing.session import RouteNetsRustSession

    get_generic_pdk().activate()

    @dataclass
    class _DummyBundle:
        links: dict[str, str] = field(default_factory=dict)

    @dataclass
    class _DummyNetlist:
        routes: dict[str, _DummyBundle] = field(default_factory=dict)
        instances: dict[str, Any] = field(default_factory=dict)

    @dataclass
    class _DummySchematic:
        netlist: _DummyNetlist = field(default_factory=_DummyNetlist)

    monkeypatch.setattr(routing_session, "load_rust_backend", lambda: SimpleNamespace())

    from uuid import uuid4

    def _session(fanout_access_mode, config=None):
        return RouteNetsRustSession(
            Component(f"dummy_unrouted_{uuid4().hex}"),
            _DummySchematic(),
            session_options(fanout_access_mode=fanout_access_mode, config=config),
        )

    # The setting is unset: the mode of the options is used.
    session = _session("off")
    assert session.settings.fanout_access_mode_normalized == "off"

    # The setting is set: it wins over the mode of the options.
    session = _session(
        "off", config=build_config(assignments=["fanout.fanout_access_mode=static-stubs"])
    )
    assert session.settings.fanout_access_mode_normalized == "static-stubs"
