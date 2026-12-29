"""Net routing order rules.

Sequential routing pays a crossing on the LATER net of a pair, and the
earlier net's greedy shortest path can seal a sibling's target pocket
(2026-09-04 braid finding). The order is therefore a knob:

- ``topological`` (default, ``discover``): source-instance depth, then
  declaration order -- LiDAR's ``comp_dist`` primary key with declaration
  tiebreak.
- ``topological-reverse``: depth, then declaration order reversed (the
  last declared net of a layer first; for fan-in/fan-out bands of a
  multi-port instance whose port stubs form a staircase).
- ``topological-stub``: depth, then the length of the net's static fan-out
  stub (the pre-routed lane from a dense multi-port instance's port to its
  routing anchor) descending, then declaration order. The stubs in front of
  a 128-port MMI form a V-shaped staircase, longest in the middle; those
  ports are the most constrained approaches and are routed first
  (2026-09-17, multiportmmi_128x128). Nets without a stub keep declaration
  order.
- ``topological-span``: depth, then grid Manhattan span ascending (shortest
  first) -- the former ``PHOTONIC_ROUTER_LAYER_ORDER=span`` experiment
  (2026-08-27), now an option.
- ``plan-crossings-desc`` / ``plan-crossings-asc``: depth, then the number
  of planned crossings of the net (topology plan; needs ``guided``),
  most/fewest first, declaration tiebreak.
- ``plan-crossings-hybrid``: ``plan-crossings-desc`` inside depth layers of
  at most ``HYBRID_DESC_MAX_LAYER_NETS`` nets, ``topological`` in larger
  layers (the 32x32 cases).

Depth is derived from the batch's own net graph so every benchmark and
every crossing mode has it (the plan is withheld in discover mode).

The default depends on the configuration (``default_net_order``):
``discover`` routes in ``topological`` order, the guided router (guided crossing
search) in ``plan-crossings-hybrid`` order; the tile router
(pre-placed crossing grids, crossings off) routes in ``topological-span``
order, because its stubs must fan into the grid planarly and planar nesting
needs the widest span routed last (2026-08-27 finding: ``benes_16x16`` and
``benes_32x32`` grid mode fail under declaration order and complete under
span order). An explicit ``--net-order`` always wins.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from typing import Protocol

from photonic_router.records.route_types import RouteJob

#: how the orders by planned crossings begin; they need the topology plan
PLAN_ORDER_PREFIX = "plan-crossings"

NET_ORDERS: tuple[str, ...] = (
    "topological",
    "topological-reverse",
    "topological-stub",
    "topological-span",
    "span",
    "plan-crossings-asc",
    "plan-crossings-desc",
    "plan-crossings-hybrid",
)

# span: the one rule without the depth key -- the nets with the nearest
# ports first across the whole net graph (owner decision of 2026-10-06, after
# the second Clements mesh's spiral: a coupler net of depth 0 routed first ran
# through an MZI interior and the MZI's 44 um feeds, depth 1, had to go
# around it).

# plan-crossings-hybrid: most planned crossings first inside a depth layer
# with at most this many nets, declaration order in larger layers. The S3
# ladder (2026-09-04) showed desc winning on every layer of up to 16 nets
# (benes8 -95 %, mm16 -23 % expansions, the mm16 braid gone) and stalling
# benes_32x32's 32-net middle stage, where the widest-span nets committed
# first form a dense pack of steep diagonals the shorter nets cannot cross.
HYBRID_DESC_MAX_LAYER_NETS = 16


def default_net_order(*, preplaced_crossing_grids: bool, guided: bool = False) -> str:
    """The net order a configuration uses when none is given explicitly.

    The tile router (pre-placed crossing grids) routes crossing-free stubs
    that must nest planarly around the grids: shortest span first.
    The guided router (guided crossing search, ``guided=True``) routes the
    planned-crossing-rich nets first inside small layers
    (``plan-crossings-hybrid``; owner decision 2026-09-08: strictly better
    or identical on every benchmark). ``discover`` keeps the declaration
    order, which Benes crossing discovery in discover mode depends on
    (widest span first).
    """
    if preplaced_crossing_grids:
        return "topological-span"
    if guided:
        return "plan-crossings-hybrid"
    return "topological"


def normalize_net_order(net_order: object) -> str:
    """The name of a net order as `NET_ORDERS` spells it: stripped and lowercased.

    Raises `ValueError` when the result is not one of `NET_ORDERS`.
    """
    value = str(net_order).strip().lower()
    if value not in NET_ORDERS:
        raise ValueError(
            "net_order must be one of "
            + ", ".join(repr(name) for name in NET_ORDERS)
            + f", got {net_order!r}"
        )
    return value


class InstanceLink(Protocol):
    """What `depth_by_node_from_jobs` reads of a job: the two instances a net joins."""

    @property
    def inst1(self) -> str:
        """The instance the net leaves."""
        ...

    @property
    def inst2(self) -> str:
        """The instance the net enters."""
        ...


def _reached_in_closing_order(
    start: str, neighbours: Mapping[str, set[str]], seen: set[str]
) -> list[str]:
    """The nodes a walk from `start` reaches that are not in `seen`, each after all it leads to.

    Adds them to `seen`. Without recursion: a chain of instances can be
    longer than the stack.
    """
    seen.add(start)
    closed: list[str] = []
    walk = [(start, iter(sorted(neighbours[start])))]
    while walk:
        node, others = walk[-1]
        following = next((other for other in others if other not in seen), None)
        if following is None:
            walk.pop()
            closed.append(node)
        else:
            seen.add(following)
            walk.append((following, iter(sorted(neighbours[following]))))
    return closed


def depth_by_node_from_jobs(jobs: Sequence[InstanceLink]) -> dict[str, int]:
    """Hops from a true source (an instance with no incoming net in `jobs`).

    The depth of an instance is one more than the largest depth of the
    instances that feed it. The instances of a cycle (a ring, a feedback
    loop, a net from an instance to itself) share one depth: one more than
    the largest depth of the instances that feed the cycle from outside,
    and 0 when nothing does. The result does not depend on the names of the
    instances or on the order of `jobs`.
    """
    feeds: dict[str, set[str]] = {}
    fed_by: dict[str, set[str]] = {}
    for job in jobs:
        feeds.setdefault(job.inst1, set()).add(job.inst2)
        feeds.setdefault(job.inst2, set())
        fed_by.setdefault(job.inst2, set()).add(job.inst1)
        fed_by.setdefault(job.inst1, set())

    # Kosaraju: the instances in the order a walk along the nets closes
    # them; then, from the one closed last, a walk against the nets
    # gathers one cycle (or one instance outside every cycle) at a time,
    # and every group is met after all the groups that feed it.
    seen: set[str] = set()
    closing_order: list[str] = []
    for root in sorted(feeds):
        if root not in seen:
            closing_order.extend(_reached_in_closing_order(root, feeds, seen))

    depth_by_node: dict[str, int] = {}
    gathered: set[str] = set()
    for root in reversed(closing_order):
        if root in gathered:
            continue
        members = set(_reached_in_closing_order(root, fed_by, gathered))
        feeders = {feeder for member in members for feeder in fed_by[member]} - members
        depth = 1 + max((depth_by_node[feeder] for feeder in feeders), default=-1)
        depth_by_node.update(dict.fromkeys(members, depth))
    return depth_by_node


def _required(mapping: Mapping[int, int] | None, order: str, what: str) -> Mapping[int, int]:
    """`mapping`, or a `ValueError` that names what the rule `order` needs."""
    if mapping is None:
        raise ValueError(f"net_order {order!r} needs {what}")
    return mapping


def _planned_crossings_key(
    order: str,
    jobs: Sequence[RouteJob],
    depth: Callable[[RouteJob], int],
    planned_crossings_by_net_id: Mapping[int, int],
) -> Callable[[RouteJob], tuple[int, ...]]:
    """The sort key of the three rules that order a depth layer by planned crossings."""
    sign = 1 if order == "plan-crossings-asc" else -1
    nets_per_depth: dict[int, int] = {}
    for job in jobs:
        nets_per_depth[depth(job)] = nets_per_depth.get(depth(job), 0) + 1

    def planned_key(job: RouteJob) -> int:
        large_layer = nets_per_depth[depth(job)] > HYBRID_DESC_MAX_LAYER_NETS
        if order == "plan-crossings-hybrid" and large_layer:
            return 0  # large layer: declaration order decides
        return sign * int(planned_crossings_by_net_id.get(int(job.net_id), 0))

    return lambda job: (depth(job), planned_key(job), int(job.route_index))


def order_route_jobs(
    jobs: Sequence[RouteJob],
    *,
    net_order: str,
    depth_by_node: Mapping[str, int],
    span_by_net_id: Mapping[int, int] | None = None,
    planned_crossings_by_net_id: Mapping[int, int] | None = None,
    stub_by_net_id: Mapping[int, int] | None = None,
) -> list[RouteJob]:
    """Sort `jobs` by the named rule; every rule but `span` starts with source
    depth, and every rule ends with declaration order (`route_index`)."""

    order = normalize_net_order(net_order)

    def depth(job: RouteJob) -> int:
        return int(depth_by_node.get(job.inst1, 0))

    def index(job: RouteJob) -> int:
        return int(job.route_index)

    if order == "topological":
        return sorted(jobs, key=lambda job: (depth(job), index(job)))
    if order == "topological-reverse":
        # Declaration order reversed inside a depth layer (2026-09-16,
        # multiportmmi_128x128 fan-in bands): the port stubs of a
        # multi-port instance form a staircase, the first route into it takes
        # the innermost corridor, so the band must be routed from the last
        # declared port back to the first.
        return sorted(jobs, key=lambda job: (depth(job), -index(job)))
    if order == "topological-stub":
        stubs = _required(stub_by_net_id, order, "stub_by_net_id")
        return sorted(
            jobs, key=lambda job: (depth(job), -int(stubs.get(int(job.net_id), 0)), index(job))
        )
    if order == "span":
        spans = _required(span_by_net_id, order, "span_by_net_id")
        return sorted(jobs, key=lambda job: (int(spans[int(job.net_id)]), index(job)))
    if order == "topological-span":
        spans = _required(span_by_net_id, order, "span_by_net_id")
        return sorted(jobs, key=lambda job: (depth(job), int(spans[int(job.net_id)]), index(job)))
    planned = _required(
        planned_crossings_by_net_id, order, "the topology plan (planned_crossings_by_net_id)"
    )
    return sorted(jobs, key=_planned_crossings_key(order, jobs, depth, planned))
