"""The router's fallbacks by name, and how often a run took each.

A fallback is a second way the router takes when the first one did not
work: a wider search, a simpler geometry, the standard router. Each has a
name here, and the place that takes it calls `take` with that name, so a
run can say which ones it needed. `scripts/logic_check.py` reports the
counts per benchmark as notes (`fallback.<name>`); a fallback that no
benchmark and no test ever takes is counted by the quality ratchet
(`docs/standards/CODING.md` rule 3.8).

The counts are per process: the flow calls `reset` when a run starts.
"""

from __future__ import annotations

from collections import Counter

#: name -> what is taken instead of what
FALLBACKS: dict[str, str] = {
    "flow.standard_router": (
        "pre-placed crossing grids were asked for, the design is not band-layered, "
        "and the standard router routes it"
    ),
    "crossings.layer_to_router": (
        "a layer with no feasible crossing structure keeps its nets for the router (per net)"
    ),
    "routing.full_grid_search": (
        "the search windows found no route and the search ran on the full grid (per route)"
    ),
    "routing.final_crossing_repair": (
        "illegal realized crossings were left after routing and a repair round "
        "ripped up and rerouted (per round)"
    ),
    "endpoint.checked_segment_rejected": (
        "the kernel rejected the checked correction of a terminal segment; "
        "that end keeps its baseline"
    ),
    "endpoint.pieces_inside_turns": (
        "the checked correction of a route found no straight run that takes up the offset "
        "between the grid and a port, and the flow took the correction of the kernel's "
        "second try, which takes it up with the straight pieces inside the turns and "
        "between two turns (per correction taken)"
    ),
    "plm.room_claim": (
        "a requirement of the path-length matching had no room for one comb on any of its "
        "ways, and its net, the nets that hold the room beside it and the other nets into the "
        "same node "
        "were ripped up and routed again (per round)"
    ),
    "plm.failure_room_not_worded": (
        "an error was raised while the text of a failed path-length matching put the room "
        "report into words, and the text holds one line in place of the room; the run ends "
        "by the failure of the matching"
    ),
    "plm.failure_not_reported": (
        "an error was raised while a failed path-length matching was reported (its groups "
        "counted, its report file written); the error is logged as a warning, the rest of "
        "the report is left out, and the run ends by the failure of the matching"
    ),
    "output.flat_copies": (
        "the GDS of a GDS circuit could not be written as the file with the routes added, "
        "and the routed layout with its flat copies of the cells is written"
    ),
    "verify.lengths_from_polygon_sides": (
        "the written GDS of a run with path-length matching holds no centre-line paths "
        "(`--centerline-paths false`), and the check of the file measures every net from "
        "the sides of its polygon, to tens of nanometres"
    ),
    "electrical.pad_wire_full_grid": (
        "the channel router could not place a pad wire and the full-grid search "
        "routed it (per wire)"
    ),
}

_taken: Counter[str] = Counter()


def take(name: str, count: int = 1) -> None:
    """Record that the fallback `name` was taken `count` times.

    Raises:
        KeyError: `name` is not in `FALLBACKS`; a fallback is named there first.
    """
    if name not in FALLBACKS:
        raise KeyError(f"unknown fallback {name!r}; name it in FALLBACKS first")
    _taken[name] += count


def taken() -> dict[str, int]:
    """How often each fallback was taken since the last `reset`, sorted by name."""
    return dict(sorted(_taken.items()))


def reset() -> None:
    """Forget the counts; the flow calls this when a run starts."""
    _taken.clear()
