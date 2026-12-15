"""The yardstick for path-length matching: the state of each case, and its pin (design note 0010, 4.4).

Usage: plm_yardstick_table.py <results_root> [--json <path>]
       [--compare <docs/plm_yardstick.json>] [--cases <name>,<name>,...]

Reads the latest run under <results_root>/<case>/plm (the archives of
scripts/results/plm_yardstick.sh) and prints a Markdown table: per case
its state and the quantities of scripts/results/plm_table.py, whose
reading of an archived run this script uses (`plm_table.cells`).

The state of a case is one of three (decision 0017), read from ONE run,
the case as it is: from its exit code and from three fields of its
SUMMARY line, `ok`, `plm_groups` and `plm_over_tolerance`, and from
nothing else:

- `matched`: exit code 0 and `ok=yes`. That verdict holds every net
  routed, no error of the verifier, the booked acceptance of the matching
  and the check of the written file (decisions 0006 and 0015).
- `routed and not matched`: `ok=no`, and `plm_groups` and
  `plm_over_tolerance` are both filled. A run fills them when its routing
  ended and its matching was analysed: a matching that fails its
  acceptance ends the run as `ok=no` with the two counts.
- `not routed`: `ok=no`, and both are `-`: the run ended before there was
  a matching to count.

Any other run gives no state: one that has not ended, one without a
SUMMARY line, one with `ok=yes` and another exit code or `ok=no` and the
exit code 0, one with only one of the two fields filled. No text of an error is read. What the reading
does not tell apart: a run whose matching passed and that is `ok=no` for
another reason (an error of the verifier, a failure of the check of the
file) also reads `routed and not matched`, with `plm_over_tolerance` 0;
the pin holds the count, so such a run is not as pinned.

`--json <path>` writes the pin. An entry holds the state and what is
compared for it: for every case the state and what it rests on, `rc`,
`ok`, `plm_groups` and `plm_over_tolerance` of the run (`null` where the
run printed `-`), and `nets`; for a matched case also every quantity
`plm_table.py` compares, with its tolerances. Times, the stamp and the
commit are information.

`--compare <json>` compares the root with that pin and exits 1 when a
case is missing or not as pinned, printing `all yardstick cases as
pinned` otherwise. That a case is not matched is its pinned state and no
failure; a state that differs from the pin is one in either direction,
and is answered by a re-pin with its reason. `--cases` names the cases
that are compared; a name the pin does not hold is an error with exit
code 2.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plm_table
from table import latest_runs

#: the config label of scripts/results/plm_yardstick.sh
CASE_CONFIG = "plm"

ORDER = [
    "elite_opa4",
    "elite_opa9",
    "elite_opa16",
    "elite_odl6",
    "elite_bba8a",
    "elite_bba8b",
    "elite_bba14",
    "cascade_16_folded_compact_700",
    "heater_s_mod_netlist_order",
]

MATCHED = "matched"
ROUTED_NOT_MATCHED = "routed and not matched"
NOT_ROUTED = "not routed"
STATES = (MATCHED, ROUTED_NOT_MATCHED, NOT_ROUTED)

#: the two fields of the SUMMARY line that a run fills once its matching was analysed
MATCHING_KEYS = ("plm_groups", "plm_over_tolerance")
#: compared for every case, whatever its state: the state, what it is read from, the nets
STATE_KEYS = ("state", "rc", "ok", "nets", *MATCHING_KEYS)
#: shown and written, never compared
INFO_KEYS = plm_table.INFO_KEYS


def state_of(run: dict) -> str | None:
    """The state of a case from its one run, given by the cells of `plm_table.cells`.

    Read are `rc`, `ok` and the two `MATCHING_KEYS`. None when the run
    does not say it: it has not ended or printed no verdict, its exit
    code and its `ok` disagree (`ok=yes` with a code that is not 0,
    `ok=no` with 0), or it filled only one of the two fields.
    """
    if run.get("rc") is None:
        return None
    if run.get("ok") == "yes":
        return MATCHED if run["rc"] == 0 else None
    if run.get("ok") != "no" or run["rc"] == 0:
        return None
    filled = [run.get(key) is not None for key in MATCHING_KEYS]
    if all(filled):
        return ROUTED_NOT_MATCHED
    return None if any(filled) else NOT_ROUTED


def row_of(run: dict) -> dict:
    """The cells of one case: its state and the cells of its run.

    The text of an error (`note` of `plm_table.cells`) is left out: it is
    no part of the yardstick.
    """
    row = {"state": state_of(run)}
    row.update({key: value for key, value in run.items() if key != "note"})
    return row


def rows_of(root: Path) -> dict[str, dict]:
    """The row of every case that has a run under `root`, the nine in their order first."""
    runs = {(case, config): run for case, config, run in latest_runs(root)}
    cases = sorted(
        (case for case, config in runs if config == CASE_CONFIG),
        key=lambda case: (ORDER.index(case) if case in ORDER else len(ORDER), case),
    )
    return {case: row_of(plm_table.cells(runs[(case, CASE_CONFIG)])) for case in cases}


def pinned(row: dict) -> dict:
    """What the pin holds of a row: the state keys, for a matched case its numbers, the information."""
    keys: tuple[str, ...] = STATE_KEYS
    if row.get("state") == MATCHED:
        keys = (
            *keys,
            *(key for key in plm_table.EXACT_KEYS if key not in keys),
            *plm_table.LENGTH_KEYS,
            *plm_table.MEASURED_SPREAD_KEYS,
        )
    return {
        key: row.get(key) for key in (*keys, *INFO_KEYS) if key in keys or row.get(key) is not None
    }


def mismatches(ours: dict, base: dict) -> list[str]:
    """What of one case is not as its entry `base` of the pin, one phrase per quantity.

    The state first. A matched case is then compared as
    `plm_table.mismatches` compares a matching circuit; a case in another
    state on the state keys only.
    """
    bad = [f"{key} missing in the pin" for key in STATE_KEYS if key not in base]
    for key in STATE_KEYS:
        if key in base and ours.get(key) != base[key]:
            bad.append(f"{key} {plm_table.fmt(base[key])}->{plm_table.fmt(ours.get(key))}")
    if base.get("state") == MATCHED and ours.get("state") == MATCHED:
        already = {phrase.split(" ", 1)[0] for phrase in bad}
        bad.extend(
            phrase
            for phrase in plm_table.mismatches(ours, base)
            if phrase.split(" ", 1)[0] not in already
        )
    return bad


def print_table(rows: dict[str, dict]) -> None:
    """The Markdown table of the states and the compared quantities."""
    fmt = plm_table.fmt
    print(
        "| case | state | rc | ok | nets | GDS length um | meander um | "
        "groups | over tol | file errors | measure | measured group spread um | "
        "measured output spread um | t_loop s | t_plm s | wall s |"
    )
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for case, c in rows.items():
        print(
            f"| {case} | {fmt(c['state'])} | {fmt(c['rc'])} | {fmt(c['ok'])} | {fmt(c['nets'])} | "
            f"{fmt(c['gds_length_um'], 3)} | {fmt(c['meander_inserted_um'], 3)} | "
            f"{fmt(c['plm_groups'])} | {fmt(c['plm_over_tolerance'])} | "
            f"{fmt(c.get('gds_length_errors'))} | {fmt(c.get('measure'))} | "
            f"{fmt(c.get('measured_group_spread_um'), 6)} | "
            f"{fmt(c.get('measured_output_spread_um'), 6)} | {fmt(c['routing_loop_s'], 1)} | "
            f"{fmt(c['plm_phase_s'], 1)} | {fmt(c['wall_s'])} |"
        )


def compare(rows: dict[str, dict], pin: dict[str, dict], named: set[str] | None) -> int:
    """Print one line per pinned case and return 1 when one is missing or not as pinned."""
    print("| case | pinned state | status |")
    print("|---|---|---|")
    bad = 0
    for case in sorted(pin, key=lambda c: (ORDER.index(c) if c in ORDER else len(ORDER), c)):
        if named is not None and case not in named:
            continue
        ours = rows.get(case)
        if ours is None:
            status = "MISSING"
        elif ours["state"] is None:
            status = "NO STATE (the run has not ended, or its SUMMARY line does not say one)"
        else:
            problems = mismatches(ours, pin[case])
            status = "as pinned" if not problems else "NOT AS PINNED " + "; ".join(problems)
        bad += status != "as pinned"
        print(f"| {case} | {pin[case].get('state')} | {status} |")
    for case in rows:
        if case not in pin:
            print(f"| {case} | -- | not in the pin (ignored) |")
    if bad:
        print(
            f"\n{bad} yardstick case(s) missing or not as pinned "
            "(a changed state is a re-pin with its reason, decision 0017)"
        )
    else:
        print("\nall yardstick cases as pinned")
    return 1 if bad else 0


def main(argv: list[str]) -> int:
    """Print the table of a results root; write or compare the pin when asked."""
    if not argv or argv[0].startswith("--"):
        print(__doc__)
        return 2
    options = argv[1:]

    def option(name: str) -> str | None:
        return options[options.index(name) + 1] if name in options else None

    rows = rows_of(Path(argv[0]))
    print_table(rows)
    json_path = option("--json")
    if json_path is not None:
        Path(json_path).write_text(
            json.dumps({case: pinned(row) for case, row in rows.items()}, indent=2) + "\n"
        )
        print(f"\nwrote {json_path} ({len(rows)} case(s))")
    pin_path = option("--compare")
    if pin_path is None:
        return 0
    pin = json.loads(Path(pin_path).read_text())
    print()
    named: set[str] | None = None
    if "--cases" in options:
        named = {name for name in (option("--cases") or "").split(",") if name}
        unknown = sorted(named - set(pin))
        if not named or unknown:
            print(
                "--cases: "
                + (f"not in the pin: {', '.join(unknown)}" if unknown else "no name given"),
                file=sys.stderr,
            )
            return 2
    return compare(rows, pin, named)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
