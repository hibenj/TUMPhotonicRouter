# 0024: The call from Python applies the `.toml` beside a circuit

Date: 2026-12-22. Status: accepted.

## Context

A circuit can have a `.toml` beside it: `[flags]`, the flags it is known
to route with, and `[config]`, settings of the router. The command line
applies both (`cli.main`). `photonic_router.route_file`, the call from
Python, did not: it warned in one line that named them and routed with
the defaults. `benchmarks/benes_16x16.py` routed from Python was
therefore another run than `route benes_16x16`, and the difference was a
warning a caller had to notice.

The thin graphical interface (issue 42) calls the router from Python.
With the old behaviour a circuit loaded on the page would route
differently from the same circuit on the command line.

## Alternatives

- **Applied by default.** One circuit, one run, whichever entry is used.
  It changes what `route_file` does for a circuit with a `.toml`.
- **Behind a parameter that is off by default.** Nothing changes for a
  caller of today. Not chosen: the two entries stay apart unless every
  caller knows the parameter, and the page would have to set it always.
- **Leave it and keep the warning.** Not chosen: see the context.

## Decision

The repository owner chose on 2026-12-22, asked whether the call from
Python applies the `.toml` as the default or behind a parameter: "nimm
die empfehlungen" (take the recommendations; recorded at issue 42). The
recommendation was: yes, as the default, and the warning goes.

`run_file` and `route_file` apply the `[flags]` and the `[config]` of the
`.toml` beside the circuit. What the caller sets goes over them, as a
flag on the command line goes over the `.toml`: a field of `config` or
`options` that differs from the default of its class is the caller's;
every other field is the `.toml`'s where the `.toml` sets it. A field is
set by the `.toml` when the command line with the `.toml` differs in it
from the command line without. `circuit_toml=False` leaves the `.toml`
out.

What the command line routes a circuit with is said by one function,
`run_arguments.run_settings`: `cli.main` calls it with its arguments,
the call from Python with none of its own, once with the `.toml` and
once without. A flag `set` in the `.toml` and the flags the tile router
drops are therefore applied alike.

## Consequences

- A circuit with a `.toml` routes from Python as from the command line.
  A caller of `route_file` of today gets another run for such a circuit
  than before; `circuit_toml=False` is the run of before. The
  `UserWarning` is gone; one log line names what was applied.
- A caller cannot set a field back to its default over a `.toml` that
  sets it: an object of options does not say which of its fields were
  set. `circuit_toml=False` and setting the wanted fields is the way.
- Every value of the command line is in one field of the options. The
  obstacle map was in two, its single fields and a whole
  `static_obstacle_config` that won over them, and a field the caller
  set was replaced by the `.toml` on the way into the map (review of
  pull request 253). The command line fills the single fields only now
  (`obstacle_mode` and `clear_port_open_cells_from_static` are two new
  ones) and the flow builds the map from them
  (`ObstacleOptions.map_config`). A caller that gives a whole
  `static_obstacle_config` gets that map; the fields of the `.toml` do
  not go into it. The clearance had a second name,
  `obstacle_clearance_um`: a value given under it goes into
  `waveguide_clearance_um` when the options are built, so a caller's
  clearance wins over the `.toml` under either name.
- A field that holds an object and is `None` by default
  (`electrical_config`, `ripup_reroute_config`) is laid over the
  `.toml` field by field when the caller gives one, against the
  defaults of its class.
- A command line without flags gives the options of `FlowOptions()`
  field by field, the fields that are `None` there included: the
  command line leaves them open where its flags say the default
  (`run_arguments.flow_options_of`), and a test holds the two to each
  other. Before 2027-01-02 it filled three of them
  (`ripup_reroute_config`, `electrical_config`,
  `waveguide_clearance_um`) with values equal to what the flow resolves
  `None` to.
- The command line has one default the classes do not have:
  `debug_timing` is on there and off in `FlowOptions()` (issue 254). It
  is not the `.toml`'s and stays as the call from Python had it, and a
  `.toml` that says `debug-timing = true` names the command line's
  default and is not seen as setting it.
- A `.toml` with a flag or a setting that cannot be taken is a
  `CircuitError` from `route_file` and a result with the end
  `WRONG_INPUT` from `run_file`, where the command line ends with exit
  code 2: all three are the wrong input of decision
  [0022](0022-the-exit-codes-of-a-run.md). `help` and `describe-circuit`
  are such flags from Python; nothing is printed and no program ends.
- `--configuration` is a switch of the command line and has no
  counterpart in the call from Python; a caller sets the options it
  stands for.
- `route_circuit` and `route_benchmark` take a circuit or options that
  are already made and apply no `.toml`, as before.
