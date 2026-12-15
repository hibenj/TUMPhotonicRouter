"""16-mode cascade, compact folded layout, at a column pitch of 700 um: a yardstick case.

The eighth case of the yardstick for path-length matching (design note
0010, section 4.4a; decision 0017). It is `cascade_16_folded_compact`
with the column pitch the circuit had before decision 0013 moved it to
800 um, and it routes with the `.toml` of that circuit. With the MMIs at
their physical length the matching found no meander here for the two
nets into `gc_out_0` and `gc_out_1` while it tried a fixed list of comb
heights; decision 0013 records the sweep of that time (fails from 700 to
750 um, clean from 760 um). Since the comb is chosen from the room
(design note 0011, slice R2) the case matches: 58 groups, 57 nets with a
meander.

Its state is pinned in `docs/plm_yardstick.json` (matched since
2026-12-15) and is no verdict on a change: a case of the yardstick does
not have to route (it is in neither `REQUIRED_CELLS` nor
`plm_baseline.sh`), and a change of its state, in either direction, is a
re-pin with its reason.
"""

from __future__ import annotations

from gdsfactory.schematic import Schematic

from benchmarks.cascade import build_cascade_schematic, internal_delays_um, node_types

N_MODES = 16
LAYOUT = "folded_compact"
COLUMN_PITCH_UM = 700.0

NODE_TYPES = node_types(N_MODES)
INTERNAL_DELAYS_UM = internal_delays_um(N_MODES)


def build_schematic() -> Schematic:
    """Build the 16-mode compact folded cascade at a column pitch of 700 um."""
    return build_cascade_schematic(N_MODES, LAYOUT, column_pitch_um=COLUMN_PITCH_UM)
