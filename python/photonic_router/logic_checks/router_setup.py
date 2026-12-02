"""Stage "router setup": what phase 2 derives for the kernel from the map and the settings.

`check_router_setup` reads the session state after phase 2 (`obstacles`:
the obstacle map's grid; `kernel`: the grid frame, the clearance radii, the
kernel's configurations and the raw static geometry) together with the
settings the radii are derived from. Lengths are in um, radii in grid cells.

Errors:

- `router_setup.frame_not_the_grid`: the grid frame the kernel was given
  differs from the obstacle map's grid in width or height
- `router_setup.bend_radius_below_minimum`: the bend radius in cells is
  below 1, or as a length it is shorter than the bend radius asked for (the
  radius is rounded up to whole cells, never down)
- `router_setup.bend_radius_not_the_kernels`: the recorded bend radius is
  not the one of the kernel's primitive library
- `router_setup.radii_not_ordered`: a radius is negative, or the core
  radius or the search's block radius exceeds the committed keep-out radius
- `router_setup.keepout_below_clearance`: with a clearance above zero, the
  committed keep-out radius as a length is shorter than half the route
  width plus the clearance; two routes one keep-out apart would then be
  closer than the clearance
- `router_setup.dense_cap_below_grid`: the kernel's cap on dense cells is
  below the number of cells of the grid; the crossing search rasterizes the
  full grid and the kernel refuses a grid above the cap
- `router_setup.static_cell_outside_grid`: a raw static cell lies outside
  the grid frame
"""

from __future__ import annotations

from typing import Any

from photonic_router.logic_checks.findings import ERROR, Finding

_EPS_UM = 1e-9


def check_router_setup(settings: Any, state: Any) -> list[Finding]:
    """The statements about phase 2's product.

    `settings` is the `SessionSettings` (`bend_radius_um`, `route_width_um`),
    `state` the `SessionState` after the setup (`obstacles`, `kernel`).
    """
    grid, kernel = state.obstacles.grid, state.kernel
    grid_size_um = float(grid.grid_size_um)
    return [
        *_frame_findings(grid, kernel.frame),
        *_bend_radius_findings(settings, kernel, grid_size_um),
        *_radii_findings(settings, kernel.radii, grid_size_um),
        *_dense_cap_findings(kernel),
        *_static_cell_findings(kernel),
    ]


def _frame_findings(grid: Any, frame: Any) -> list[Finding]:
    have = (int(frame.grid_width), int(frame.grid_height))
    want = (int(grid.width), int(grid.height))
    if have == want:
        return []
    return [Finding("router_setup.frame_not_the_grid", ERROR, "grid frame", f"{have} != {want}")]


def _bend_radius_findings(settings: Any, kernel: Any, grid_size_um: float) -> list[Finding]:
    findings: list[Finding] = []
    cells = int(kernel.radii.bend_radius_cells)
    asked_um = settings.bend_radius_um
    if cells < 1 or (asked_um is not None and cells * grid_size_um < float(asked_um) - _EPS_UM):
        findings.append(
            Finding(
                "router_setup.bend_radius_below_minimum",
                ERROR,
                "bend radius",
                f"{cells} cells of {grid_size_um} um, asked {asked_um} um",
            )
        )
    kernels = int(kernel.primitive_cfg.bend_radius_cells)
    if cells != kernels:
        findings.append(
            Finding(
                "router_setup.bend_radius_not_the_kernels",
                ERROR,
                "bend radius",
                f"recorded {cells}, primitive library {kernels}",
            )
        )
    return findings


def _radii_findings(settings: Any, radii: Any, grid_size_um: float) -> list[Finding]:
    findings: list[Finding] = []
    commit = int(radii.commit_radius_cells)
    core = int(radii.core_commit_radius_cells)
    block = int(radii.block_radius_cells)
    if min(commit, core, block) < 0 or core > commit or block > commit:
        findings.append(
            Finding(
                "router_setup.radii_not_ordered",
                ERROR,
                "clearance radii",
                f"core {core}, block {block}, commit {commit}",
            )
        )
    clearance_um = float(radii.route_clearance_um)
    needed_um = float(settings.route_width_um) / 2.0 + clearance_um
    if clearance_um > 0.0 and commit * grid_size_um < needed_um - _EPS_UM:
        findings.append(
            Finding(
                "router_setup.keepout_below_clearance",
                ERROR,
                "committed keep-out",
                f"{commit} cells of {grid_size_um} um, needs {needed_um} um",
            )
        )
    return findings


def _dense_cap_findings(kernel: Any) -> list[Finding]:
    cells = int(kernel.frame.grid_width) * int(kernel.frame.grid_height)
    cap = int(kernel.astar_cfg.max_dense_obstacle_cells)
    if cap >= cells:
        return []
    return [
        Finding(
            "router_setup.dense_cap_below_grid", ERROR, "dense cell cap", f"{cap} < {cells} cells"
        )
    ]


def _static_cell_findings(kernel: Any) -> list[Finding]:
    width, height = int(kernel.frame.grid_width), int(kernel.frame.grid_height)
    return [
        Finding("router_setup.static_cell_outside_grid", ERROR, f"cell ({x}, {y})")
        for x, y in sorted(kernel.static.raw_static_cells)
        if not (0 <= x < width and 0 <= y < height)
    ]
