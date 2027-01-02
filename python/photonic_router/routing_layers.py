"""Routing-layer and component-port access configuration helpers."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from fnmatch import fnmatchcase

Layer = tuple[int, int]

#: The waveguide the router draws: the width of a route and the layer of
#: its polygons. The one place that says them. The drawing
#: (`records/polygon_realization.py`), the verifier
#: (`verify/photonic_verification.py`), the readers of the written file
#: (`verify/gds_lengths.py`), the tiles (`crossings/`), the obstacle layers
#: below and the reader of a GDS (`circuits/gds_source.py`) take them from
#: here; `tests/test_one_place_for_the_width_and_layer_of_a_route.py`
#: holds that. Neither is a setting of a run (issue 241).
ROUTE_WIDTH_UM: float = 0.5
ROUTE_LAYER: Layer = (1, 0)

OPTICAL_OBSTACLE_LAYERS: tuple[Layer, ...] = (ROUTE_LAYER,)

HEATER_METAL_OBSTACLE_LAYERS: tuple[Layer, ...] = (
    (47, 0),  # HEATER
    (45, 0),  # M2
    (49, 0),  # M3 / MTOP
    (125, 0),  # Routed electrical metal
    (44, 0),  # VIA1
    (43, 0),  # VIA2
)

#: The layer of the centre-line paths (`records/centerline_paths.py`). A
#: number of its own, not a datatype of layer 1: the paths are as wide as
#: the waveguide, and a flow that merges every datatype of layer 1 would
#: take them for waveguide. It is in none of the obstacle lists above, and
#: 201 is free in the generic layer map of gdsfactory.
CENTERLINE_LAYER: Layer = (201, 0)

HEATER_OPTICAL_ACCESS_LENGTH_UM = 20.0
HEATER_OPTICAL_ACCESS_WIDTH_UM = 12.0


@dataclass(frozen=True)
class ComponentPortAccessRule:
    """Directional port-access policy for selected component ports.

    The rule only describes how large an access opening should be for a
    matching port. The router still decides per net which source/target port
    openings are passed as temporary ``opened_cells``.
    """

    component_name_pattern: str
    port_names: tuple[str, ...]
    access_length_um: float
    access_width_um: float
    port_types: tuple[str, ...] = ("optical",)
    # When true, the router additionally opens the owning instance's own static
    # geometry on the port-facing side (the heater pad case, see
    # ``_instance_static_geometry_open_cells``). Off by default: a rule that only sizes
    # the access runway must never make the component's interior routable.
    opens_instance_static_geometry: bool = False

    def matches(
        self,
        *,
        component_name: str | None,
        port_name: str | None,
        port_type: str | None = None,
    ) -> bool:
        """Whether this rule governs the given port.

        ``component_name`` must match ``component_name_pattern`` as a
        case-sensitive shell-style pattern (``fnmatchcase``) and ``port_name``
        must be one of ``port_names``. ``port_type`` is checked against
        ``port_types`` only when it is given. A missing or empty component or
        port name never matches.
        """
        if not component_name or not port_name:
            return False
        if not fnmatchcase(component_name, self.component_name_pattern):
            return False
        if port_name not in self.port_names:
            return False
        if port_type is None:
            return True
        return port_type in self.port_types


HEATER_OPTICAL_PORT_ACCESS_RULES: tuple[ComponentPortAccessRule, ...] = (
    ComponentPortAccessRule(
        component_name_pattern="straight_heater_metal*",
        port_names=("o1", "o2"),
        access_length_um=HEATER_OPTICAL_ACCESS_LENGTH_UM,
        access_width_um=HEATER_OPTICAL_ACCESS_WIDTH_UM,
        opens_instance_static_geometry=True,
    ),
)


def get_routing_obstacle_layers(
    *,
    include_heaters: bool = False,
) -> tuple[Layer, ...]:
    """Return the static obstacle layers used for optical routing."""

    layers: list[Layer] = list(OPTICAL_OBSTACLE_LAYERS)
    if include_heaters:
        layers.extend(HEATER_METAL_OBSTACLE_LAYERS)
    return _dedupe_layers(layers)


# Rules registered at run time by flow stages that create components on the
# fly (e.g. pre-placed crossing grids). Consulted after the static rules.
REGISTERED_PORT_ACCESS_RULES: list[ComponentPortAccessRule] = []


def register_component_port_access_rule(rule: ComponentPortAccessRule) -> None:
    """Register a run-time port access rule (idempotent for identical rules)."""

    if rule not in REGISTERED_PORT_ACCESS_RULES:
        REGISTERED_PORT_ACCESS_RULES.append(rule)


def find_component_port_access_rule(
    *,
    component_name: str | None,
    port_name: str | None,
    port_type: str | None = None,
    rules: Iterable[ComponentPortAccessRule] | None = None,
) -> ComponentPortAccessRule | None:
    """Return the first access rule matching a component port.

    With ``rules`` unset, the static heater rules are consulted first, then
    any run-time registered rules.
    """

    if rules is None:
        rules = (*HEATER_OPTICAL_PORT_ACCESS_RULES, *REGISTERED_PORT_ACCESS_RULES)
    for rule in rules:
        if rule.matches(
            component_name=component_name,
            port_name=port_name,
            port_type=port_type,
        ):
            return rule
    return None


def _dedupe_layers(layers: Iterable[Layer]) -> tuple[Layer, ...]:
    seen: set[Layer] = set()
    ordered: list[Layer] = []
    for layer, datatype in layers:
        normalized = (int(layer), int(datatype))
        if normalized in seen:
            continue
        seen.add(normalized)
        ordered.append(normalized)
    return tuple(ordered)
