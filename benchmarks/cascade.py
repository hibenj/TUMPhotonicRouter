"""Parametric N-mode cascade benchmark builder.

Generalizes `benchmarks/heater_s_mod.py` (the hand-written 8-mode "folded"
cascade) to any even mode count >= 4, in two layouts:

- "folded": cascade MZI columns fold -- column 0 holds MZI 0 alone, every
  later column holds two MZIs stacked (the lower one fed by a loop-back
  route), as in `heater_s_mod`.
- "diagonal": one cascade MZI per column, keeping the folded layout's
  1000 um column pitch.
- "compact": the diagonal at the smallest column pitch that routes clean
  (`COMPACT_COLUMN_PITCH_UM`, measured by the sweep its comment records).
- "folded_compact": the fold at a compact column pitch: 40 um over the
  smallest at which the 16-mode fold routes clean
  (`FOLDED_COMPACT_COLUMN_PITCH_UM`, whose comment records the sweeps).
  Every layout takes an explicit `column_pitch_um` too.

Topology: state preparation (`N/2` lanes, each MMI, phase shifter, MMI,
phase shifter), a chain of `N-3` cascade MZIs each on the next mode pair
(MMI, phase shifter, MMI), and tomography (`N/2` lanes, each phase shifter,
MMI, phase shifter, MMI): `3N-3` heaters in total, 21 for N = 8 (the pad
count of the handcrafted `heater_s_mod` reference layout).

The folded 8-mode output of `build_cascade_schematic(8, "folded")` is the
generated twin of
`heater_s_mod.build_schematic()` (same instances, placements and net
endpoint pairs; net names and order may differ).
"""

from __future__ import annotations

from typing import Literal

from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

Layout = Literal["folded", "diagonal", "compact", "folded_compact"]

# --- geometry constants (all um), read off `heater_s_mod` -----------------
GC_PITCH_UM = 127.0
PATH_OFFSET_Y_UM = 40.0
MMI_LOWER_INPUT_OFFSET_Y_UM = -0.625
MMI_UPPER_INPUT_OFFSET_Y_UM = 0.625

FIRST_MMI_X_UM = 160.0
HEATER_X_UM = 300.0
SECOND_MMI_X_UM = 720.0
POST_HEATER_X_UM = 820.0

CASCADE_COLUMN0_X_UM = 1340.0
CASCADE_COLUMN_BASE_X_UM = 2200.0
CASCADE_COLUMN_PITCH_UM = 1000.0
# The compact diagonal's column pitch, pinned by the sweep of 2026-10-05:
# the 8-, 12- and 16-mode cascades all route clean with the stable configuration down to 610 um
# and all fail at 600 um at the same optical spot (the mode net from
# `mmi_b_2.o4` into MZI 3's lower input finds no route through the gap
# between MZI 2's second MMI and MZI 3's first MMI, which share a row);
# 620 um is pinned instead of 610 because the last 10 um cost extra
# path-length matching (16 modes: 29.0 -> 31.8 mm of inserted meander, 12
# modes: 15.6 -> 16.9 mm) and 610 sits on the cliff.
COMPACT_COLUMN_PITCH_UM = 620.0
# The fold's compact column pitch (sweep of 2026-10-05): the folded 8-, 12-
# and 16-mode cascades route clean down to
# 750 / 610 / 660 um (8 modes to 700 once the verifier's spacing check got
# its tolerance); 16 modes fail at 650 um because the path-length matching
# can no longer place its meanders, 12 modes at 600 um at the optical spot
# of the diagonal. 700 um kept 40 um over that meander limit.
# Since the MMIs carry their physical length as internal delay (decision
# 0012; sweep of 2026-12-10, 16 modes only): the fold fails at 700 to
# 750 um, where the matching finds no meander for the two nets into
# `gc_out_0` and `gc_out_1` (9649.92 um each), and routes clean at 760,
# 780 and 800 um. 800 um keeps the 40 um over the limit; the 8- and
# 12-mode folds were not swept again.
# Since the matching takes a comb at the exact amplitude the room leaves
# (design note 0011, slice R2, 2026-12-15) the 16-mode fold matches at
# 700 um; no other pitch was run again, and the pitch stays at 800 um
# until the sweep is (question 3 of section 7 of that note).
FOLDED_COMPACT_COLUMN_PITCH_UM = 800.0
CASCADE_HEATER_DX_UM = 140.0
CASCADE_SECOND_MMI_DX_UM = 560.0
CASCADE_CENTER_Y_STEP_UM = MMI_LOWER_INPUT_OFFSET_Y_UM - MMI_UPPER_INPUT_OFFSET_Y_UM  # -1.25

TOMOGRAPHY_PRE_HEATER_MIN_GAP_UM = 740.0
# Offsets from the tomography pre-heater's own x (not from the last cascade
# column): the four constants below used to be fixed deltas from the last
# cascade column (1160, 1300, 1720, 2140 um at the old fixed 740 um gap);
# kept as deltas from the pre-heater so a wider gap (Rule E, below) carries
# every later tomography offset with it unchanged.
TOMOGRAPHY_FIRST_MMI_OFFSET_UM = 420.0
TOMOGRAPHY_POST_HEATER_OFFSET_UM = 560.0
TOMOGRAPHY_SECOND_MMI_OFFSET_UM = 980.0
TOMOGRAPHY_OUTPUT_GC_OFFSET_UM = 1400.0

# The pad pitch the electrical router's pad row uses
# (`photonic_router.electrical.types.DEFAULT_PAD_PITCH_UM`); not imported here
# to keep this benchmark module free of a dependency on the electrical
# router, mirroring every other geometry constant in this file (read off
# `heater_s_mod` / the router's own defaults, not imported).
PAD_PITCH_UM = 130.0


def _tomography_gap_um(lane_count: int) -> float:
    """Rule E: the tomography pre-heater gap.

    The pre-heater bundle needs room for ``lane_count`` individual pad
    columns plus the bus pad plus one spare slot ((lane_count + 2) slots at
    the pad pitch) between the last cascade heater's committed pad and its
    own corridor's first lane, or its pad columns land inward of their own
    corridor lane. ``needed_um`` comes from a simplified geometry
    (``x_c + 140`` for the last cascade heater, "100 um
    long", against ``X = x_c + 560`` for the pre-heater column): exits at
    ``x_c + 240`` and ``X + gap``, so ``gap >= (lane_count + 2) * 130 - 240``.
    The PDK's actual `straight_heater_metal` electrical ports sit further out
    (``r_e*`` averages +330.4 um past placement x, ``l_e*`` -10.4 um, not a
    clean "100 um long" heater), so this formula is *not* a literal exit-to-
    exit distance; kept anyway because a gap sweep against the real
    electrical pipeline (`route_electrical_heaters`) confirms it clears the
    corridor: for N = 12 (lane_count = 6) 780 still fails, 800 (this
    formula's value) is the first gap that succeeds; for N = 16
    (lane_count = 8) the tomography-only failures clear between 900 and
    1040, well under this formula's 1060. Never below the 740 um the 8-mode
    cascade needs to stay byte-identical to `heater_s_mod` (lane_count = 4
    there; the formula's own value for that case is 540, well under 740, so
    `max` leaves it untouched).
    """
    needed_um = (lane_count + 2) * PAD_PITCH_UM - 240.0
    return max(TOMOGRAPHY_PRE_HEATER_MIN_GAP_UM, needed_um)


def _validate_n_modes(n_modes: int) -> None:
    if n_modes % 2 != 0 or n_modes < 4:
        raise ValueError(f"n_modes must be even and at least 4. Got {n_modes}.")


def node_types(n_modes: int) -> dict[str, str]:
    """Same vocabulary as `heater_s_mod._node_types`: couplers input/output,
    everything else gate."""
    _validate_n_modes(n_modes)
    lane_count = n_modes // 2
    cascade_count = n_modes - 3
    types: dict[str, str] = {}
    for idx in range(n_modes):
        types[f"gc_in_{idx}"] = "input"
        types[f"gc_out_{idx}"] = "output"
    for k in range(lane_count):
        types[f"mmi_a_{k}"] = "gate"
        types[f"heater_{k}"] = "gate"
        types[f"mmi_b_{k}"] = "gate"
        types[f"heater_post_{k}"] = "gate"
    for j in range(cascade_count):
        types[f"mmi_extra_{2 * j}"] = "gate"
        types[f"heater_extra_{j}"] = "gate"
        types[f"mmi_extra_{2 * j + 1}"] = "gate"
    for k in range(lane_count):
        types[f"heater_extra_{cascade_count + k}"] = "gate"
        types[f"mmi_extra_{2 * cascade_count + k}"] = "gate"
        types[f"heater_extra_{cascade_count + lane_count + k}"] = "gate"
        types[f"mmi_extra_{2 * cascade_count + lane_count + k}"] = "gate"
    return types


#: The light's path through the default `mmi2x2`: its body (`length_mmi`,
#: 5.5 um) and its two tapers (`length_taper`, 10 um each). The internal
#: delay of a component is its physical length (decision 0012).
MMI_PATH_LENGTH_UM = 25.5


def internal_delay_um(instance_name: str) -> float | str:
    """The internal delay of an instance of the cascades and of `heater_s_mod`, by its name:
    "auto" for a heater (its own length), the MMI's path for an MMI, 0.0 for a coupler."""
    if instance_name.startswith("heater_"):
        return "auto"
    if instance_name.startswith("mmi_"):
        return MMI_PATH_LENGTH_UM
    return 0.0


def internal_delays_um(n_modes: int) -> dict[str, float | str]:
    """The internal delay of every instance (`internal_delay_um`)."""
    return {name: internal_delay_um(name) for name in node_types(n_modes)}


def _column_of(mzi_index: int, layout: Layout) -> int:
    """Cascade column holding MZI `mzi_index`."""
    if layout in ("folded", "folded_compact"):
        return 0 if mzi_index == 0 else (mzi_index + 1) // 2
    return mzi_index


def _column_x(column: int, column_pitch_um: float) -> float:
    """x of cascade column `column`: column 0 and the base of column 1 are
    fixed, every later column one pitch further."""
    if column == 0:
        return CASCADE_COLUMN0_X_UM
    return CASCADE_COLUMN_BASE_X_UM + (column - 1) * column_pitch_um


def default_column_pitch_um(layout: Layout) -> float:
    """The layout's column pitch: the fold's 1000 um for folded and diagonal,
    the sweeps' values for compact and folded_compact."""
    if layout == "compact":
        return COMPACT_COLUMN_PITCH_UM
    if layout == "folded_compact":
        return FOLDED_COMPACT_COLUMN_PITCH_UM
    return CASCADE_COLUMN_PITCH_UM


def build_cascade_schematic(
    n_modes: int,
    layout: Layout,
    *,
    column_pitch_um: float | None = None,
) -> Schematic:
    """Build the N-mode cascade benchmark (state prep, cascade MZIs, tomography).

    `n_modes` must be even and >= 4. `layout` is "folded" (the handcrafted
    fold, the twin of `heater_s_mod` for `n_modes == 8`), "diagonal" (one
    cascade MZI per column, the fold's column pitch), "compact" (the
    diagonal at `COMPACT_COLUMN_PITCH_UM`) or "folded_compact" (the fold at
    `FOLDED_COMPACT_COLUMN_PITCH_UM`). `column_pitch_um` overrides the
    layout's pitch (the distance between consecutive cascade columns from
    column 1 on; column 0 and column 1 stay where they are).
    """
    _validate_n_modes(n_modes)
    if layout not in ("folded", "diagonal", "compact", "folded_compact"):
        raise ValueError(
            f"layout must be 'folded', 'diagonal', 'compact' or 'folded_compact'. Got {layout!r}."
        )
    if column_pitch_um is None:
        column_pitch_um = default_column_pitch_um(layout)
    if column_pitch_um <= 0:
        raise ValueError(f"column_pitch_um must be positive. Got {column_pitch_um}.")

    pdk = get_generic_pdk()
    pdk.activate()

    schematic = Schematic()
    gc_instance = Instance(component="grating_coupler_te")
    mmi_instance = Instance(component="mmi2x2")
    heater_instance = Instance(component="straight_heater_metal")

    lane_count = n_modes // 2
    cascade_count = n_modes - 3

    # --- shared geometry ---------------------------------------------------
    gc_y = [((n_modes - 1) / 2 - idx) * GC_PITCH_UM for idx in range(n_modes)]
    lane_centers_y = [(gc_y[2 * k] + gc_y[2 * k + 1]) / 2 for k in range(lane_count)]

    cascade_column = [_column_of(j, layout) for j in range(cascade_count)]
    cascade_first_x = [_column_x(col, column_pitch_um) for col in cascade_column]
    cascade_heater_x = [x + CASCADE_HEATER_DX_UM for x in cascade_first_x]
    cascade_second_x = [x + CASCADE_SECOND_MMI_DX_UM for x in cascade_first_x]

    cascade_center_y: list[float] = [0.0] * cascade_count
    for j in range(cascade_count):
        if j % 2 == 0:
            cascade_center_y[j] = (
                lane_centers_y[j // 2 + 1] + PATH_OFFSET_Y_UM - MMI_LOWER_INPUT_OFFSET_Y_UM
            )
        else:
            cascade_center_y[j] = cascade_center_y[j - 1] + CASCADE_CENTER_Y_STEP_UM
    cascade_heater_y = [
        cascade_center_y[j] + (PATH_OFFSET_Y_UM if j % 2 == 0 else -PATH_OFFSET_Y_UM)
        for j in range(cascade_count)
    ]

    tomography_x = cascade_second_x[cascade_count - 1]
    tomo_pre_heater_x = tomography_x + _tomography_gap_um(lane_count)
    tomo_first_mmi_x = tomo_pre_heater_x + TOMOGRAPHY_FIRST_MMI_OFFSET_UM
    tomo_post_heater_x = tomo_pre_heater_x + TOMOGRAPHY_POST_HEATER_OFFSET_UM
    tomo_second_mmi_x = tomo_pre_heater_x + TOMOGRAPHY_SECOND_MMI_OFFSET_UM
    tomo_output_gc_x = tomo_pre_heater_x + TOMOGRAPHY_OUTPUT_GC_OFFSET_UM

    def first_mmi(j: int) -> str:
        return f"mmi_extra_{2 * j}"

    def second_mmi(j: int) -> str:
        return f"mmi_extra_{2 * j + 1}"

    def cascade_heater(j: int) -> str:
        return f"heater_extra_{j}"

    def mode_target(mode: int) -> tuple[str, str]:
        """Instance, port that carries `mode` into tomography."""
        lane = mode // 2
        if mode % 2 == 0:
            return f"heater_extra_{cascade_count + lane}", "o1"
        return f"mmi_extra_{2 * cascade_count + lane}", "o1"

    def add_net(p1: str, p2: str) -> None:
        p1_inst, p1_port = p1.split(",")
        p2_inst, p2_port = p2.split(",")
        schematic.add_net(Net(p1=p1, p2=p2, name=f"{p1_inst}_{p1_port}_to_{p2_inst}_{p2_port}"))

    # --- instances: lanes ----------------------------------------------------
    for k in range(lane_count):
        upper_idx = 2 * k
        lower_idx = upper_idx + 1
        center_y = lane_centers_y[k]
        schematic.add_instance(
            f"gc_in_{upper_idx}", gc_instance, Placement(x=0.0, y=gc_y[upper_idx], mirror=True)
        )
        schematic.add_instance(
            f"gc_in_{lower_idx}", gc_instance, Placement(x=0.0, y=gc_y[lower_idx], mirror=True)
        )
        schematic.add_instance(
            f"mmi_a_{k}", mmi_instance, Placement(x=FIRST_MMI_X_UM, y=center_y, rotation=0)
        )
        schematic.add_instance(
            f"heater_{k}",
            heater_instance,
            Placement(x=HEATER_X_UM, y=center_y + PATH_OFFSET_Y_UM, rotation=0),
        )
        schematic.add_instance(
            f"mmi_b_{k}", mmi_instance, Placement(x=SECOND_MMI_X_UM, y=center_y, rotation=0)
        )
        schematic.add_instance(
            f"heater_post_{k}",
            heater_instance,
            Placement(x=POST_HEATER_X_UM, y=center_y + PATH_OFFSET_Y_UM, rotation=0),
        )
        schematic.add_instance(
            f"gc_out_{upper_idx}",
            gc_instance,
            Placement(x=tomo_output_gc_x, y=gc_y[upper_idx], rotation=0),
        )
        schematic.add_instance(
            f"gc_out_{lower_idx}",
            gc_instance,
            Placement(x=tomo_output_gc_x, y=gc_y[lower_idx], rotation=0),
        )

    # --- instances: cascade MZIs ----------------------------------------------
    for j in range(cascade_count):
        schematic.add_instance(
            first_mmi(j),
            mmi_instance,
            Placement(x=cascade_first_x[j], y=cascade_center_y[j], rotation=0),
        )
        schematic.add_instance(
            cascade_heater(j),
            heater_instance,
            Placement(x=cascade_heater_x[j], y=cascade_heater_y[j], rotation=0),
        )
        schematic.add_instance(
            second_mmi(j),
            mmi_instance,
            Placement(x=cascade_second_x[j], y=cascade_center_y[j], rotation=0),
        )

    # --- instances: tomography ----------------------------------------------
    for k in range(lane_count):
        center_y = lane_centers_y[k]
        schematic.add_instance(
            f"heater_extra_{cascade_count + k}",
            heater_instance,
            Placement(x=tomo_pre_heater_x, y=center_y + PATH_OFFSET_Y_UM, rotation=0),
        )
        schematic.add_instance(
            f"mmi_extra_{2 * cascade_count + k}",
            mmi_instance,
            Placement(x=tomo_first_mmi_x, y=center_y, rotation=0),
        )
        schematic.add_instance(
            f"heater_extra_{cascade_count + lane_count + k}",
            heater_instance,
            Placement(x=tomo_post_heater_x, y=center_y + PATH_OFFSET_Y_UM, rotation=0),
        )
        schematic.add_instance(
            f"mmi_extra_{2 * cascade_count + lane_count + k}",
            mmi_instance,
            Placement(x=tomo_second_mmi_x, y=center_y, rotation=0),
        )

    # --- nets: lanes ------------------------------------------------------
    for k in range(lane_count):
        upper_idx = 2 * k
        lower_idx = upper_idx + 1
        add_net(f"gc_in_{upper_idx},o1", f"mmi_a_{k},o2")
        add_net(f"gc_in_{lower_idx},o1", f"mmi_a_{k},o1")
        add_net(f"mmi_a_{k},o3", f"heater_{k},o1")
        add_net(f"heater_{k},o2", f"mmi_b_{k},o2")
        add_net(f"mmi_a_{k},o4", f"mmi_b_{k},o1")
        add_net(f"mmi_b_{k},o3", f"heater_post_{k},o1")

        if k == 0:
            target_inst, target_port = mode_target(0)
        else:
            target_inst, target_port = first_mmi(2 * (k - 1)), "o1"
        add_net(f"heater_post_{k},o2", f"{target_inst},{target_port}")

        if k == 0:
            target_inst, target_port = first_mmi(0), "o2"
        elif k == lane_count - 1:
            target_inst, target_port = mode_target(n_modes - 1)
        else:
            target_inst, target_port = first_mmi(2 * k - 1), "o1"
        add_net(f"mmi_b_{k},o4", f"{target_inst},{target_port}")

    # --- nets: cascade MZIs -------------------------------------------------
    for j in range(cascade_count):
        heater = cascade_heater(j)
        if j % 2 == 0:
            add_net(f"{first_mmi(j)},o3", f"{heater},o1")
            add_net(f"{heater},o2", f"{second_mmi(j)},o2")
            add_net(f"{first_mmi(j)},o4", f"{second_mmi(j)},o1")
        else:
            add_net(f"{first_mmi(j)},o4", f"{heater},o1")
            add_net(f"{heater},o2", f"{second_mmi(j)},o1")
            add_net(f"{first_mmi(j)},o3", f"{second_mmi(j)},o2")

        target_inst, target_port = mode_target(j + 1)
        add_net(f"{second_mmi(j)},o3", f"{target_inst},{target_port}")

        if j < cascade_count - 1:
            add_net(f"{second_mmi(j)},o4", f"{first_mmi(j + 1)},o2")
        else:
            target_inst, target_port = mode_target(n_modes - 2)
            add_net(f"{second_mmi(j)},o4", f"{target_inst},{target_port}")

    # --- nets: tomography ---------------------------------------------------
    for k in range(lane_count):
        pre_heater = f"heater_extra_{cascade_count + k}"
        tomo_first = f"mmi_extra_{2 * cascade_count + k}"
        post_heater = f"heater_extra_{cascade_count + lane_count + k}"
        tomo_second = f"mmi_extra_{2 * cascade_count + lane_count + k}"
        add_net(f"{pre_heater},o2", f"{tomo_first},o2")
        add_net(f"{tomo_first},o3", f"{post_heater},o1")
        add_net(f"{post_heater},o2", f"{tomo_second},o2")
        add_net(f"{tomo_first},o4", f"{tomo_second},o1")
        add_net(f"{tomo_second},o3", f"gc_out_{2 * k},o1")
        add_net(f"{tomo_second},o4", f"gc_out_{2 * k + 1},o1")

    return schematic


if __name__ == "__main__":
    import sys
    from pathlib import Path

    repo_root = Path(__file__).resolve().parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    from photonic_router.records.layout_from_schematic import layout_from_schematic

    schematic = build_cascade_schematic(8, "folded")
    print("Schematic instances:", list(schematic.netlist.instances.keys()))
    print("Schematic placements:", list(schematic.placements.keys()))
    print("\nNets defined:")
    for net_name, bundle in schematic.netlist.routes.items():
        print(f"  - {net_name}: {bundle.links}")
    print(f"\nTotal nets: {len(schematic.netlist.routes)}")

    layout = layout_from_schematic(schematic)
    print(f"Opening unrouted benchmark layout in KLayout: {layout.name}")
    layout.show()
