"""Rip up routed nets and route them again together: the one function that does it.

Every pass that routes nets a second time (the detour pass of
`detour_pass.py`, the crossing repair of `verify_repair.py`) calls
`rip_up_and_reroute`: the nets are taken out of the kernel and out of the
bookkeeping, packed with `native_route_jobs` and routed in one negotiated
batch against everything else that is committed, the same batch the first
routing runs (`dispatch.py`). What a pass does before the call (which nets,
which cells it closes) and with a batch that fails is the pass's own rule;
the outcome says what the kernel answered.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from photonic_router.routing.dispatch import (
    NEGOTIATED_MAX_ROUNDS,
    native_route_jobs,
    record_route,
)
from photonic_router.routing.finalize import (
    append_target_fanout_stubs_after_correction,
    apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids,
)
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.state import SessionState


@dataclass(frozen=True)
class RerouteOutcome:
    """What the kernel answered to one batch of ripped-up nets."""

    #: the kernel's status; "routed" when every net of the batch has a route
    status: str
    #: the nets the kernel returned a route for, in the batch's order
    routed_net_ids: tuple[int, ...]
    #: the net the batch stopped at, when the kernel names one
    failed_net_id: int | None
    #: the kernel's error text, when it gives one
    error: str | None

    @property
    def routed(self) -> bool:
        """Whether every net of the batch is routed and recorded."""
        return self.status == "routed"

    def failure_text(self) -> str:
        """The outcome of a failed batch in words."""
        return f"status {self.status!r}, failed net id {self.failed_net_id!r}, error {self.error!r}"


def rip_up_and_reroute(
    settings: SessionSettings, state: SessionState, net_ids: Sequence[int]
) -> RerouteOutcome:
    """Rip up the nets of `net_ids` and route them again in one negotiated batch.

    The nets are routed in the order given. When the kernel routes all of
    them, each new route is recorded. With checked endpoint correction on,
    a net without a crossing is corrected at its endpoints as after the
    first routing, and a net that ends at a target fan-out anchor gets the
    anchor's stub again, so its record ends at the port. When the batch
    fails, the nets stay ripped up and nothing is recorded; the caller
    decides what that means.

    A rerouted net that has a crossing is not corrected at its endpoints:
    the two passes called here leave it to the crossing-aware pass, which
    only the first routing runs (`finalize_routing_results`). Its record
    then has no centre line, and the run ends at the realization with
    "reached realization without a corrected centerline"; or, when the net
    starts at a source fan-out stub, the search's line joined to the stub,
    which ends on the grid and not on the port, and the verification
    reports `target_port_not_connected`. Both end the run as not in order.
    The copies this function replaces behaved the same; it is a known
    limit, not built here.
    """
    router = state.kernel.router
    for net_id in net_ids:
        router.ripup_route(int(net_id))
        state.search.bookkeeping.clear_route(int(net_id))
    jobs_by_id = state.run.route_jobs_by_id
    batch_jobs = native_route_jobs(state, (jobs_by_id[int(net_id)] for net_id in net_ids))
    opened_by_id = {int(job.net_id): job.opened_cells for job in batch_jobs}
    result = dict(
        router.route_many_with_negotiated_repair_and_commit(
            batch_jobs,
            state.kernel.radii.block_radius_cells,
            state.kernel.radii.commit_radius_cells,
            state.kernel.radii.core_commit_radius_cells,
            NEGOTIATED_MAX_ROUNDS,
            float(state.run.repair_config.history_weight),
            int(state.run.repair_config.history_increment),
        )
    )
    entries = [dict(raw_entry) for raw_entry in result.get("routes", [])]
    failed = result.get("failed_net_id")
    error = result.get("error")
    outcome = RerouteOutcome(
        status=str(result.get("status", "")),
        routed_net_ids=tuple(int(entry["net_id"]) for entry in entries),
        failed_net_id=None if failed is None else int(failed),
        error=None if error is None else str(error),
    )
    if not outcome.routed:
        return outcome
    for entry in entries:
        net_id = int(entry["net_id"])
        record_route(settings, state, jobs_by_id[net_id], entry["route"], opened_by_id[net_id])
    if settings.enable_checked_endpoint_correction and outcome.routed_net_ids:
        apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids(
            settings, state, outcome.routed_net_ids, record_pipeline_timing=False
        )
    append_target_fanout_stubs_after_correction(state, outcome.routed_net_ids)
    return outcome
