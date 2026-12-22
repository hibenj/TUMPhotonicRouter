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

## Consequences

- A circuit with a `.toml` routes from Python as from the command line.
  A caller of `route_file` of today gets another run for such a circuit
  than before; `circuit_toml=False` is the run of before. The
  `UserWarning` is gone; one log line names what was applied.
- A caller cannot set a field back to its default over a `.toml` that
  sets it: an object of options does not say which of its fields were
  set. `circuit_toml=False` and setting the wanted fields is the way.
- A field that holds an object and is `None` by default
  (`static_obstacle_config`, `electrical_config`) is taken whole: when
  the caller sets one, nothing of the `.toml` goes into it.
- The command line has a few defaults of its own that the classes do not
  have (`debug_timing`); they are not the `.toml`'s and stay as the call
  from Python had them.
- A `.toml` with a flag or a setting that cannot be taken is a
  `CircuitError` from Python, where the command line ends with exit
  code 2: both are the wrong input of decision
  [0022](0022-the-exit-codes-of-a-run.md).
- `--configuration` is a switch of the command line and has no
  counterpart in the call from Python; a caller sets the options it
  stands for.
- `route_circuit` and `route_benchmark` take a circuit or options that
  are already made and apply no `.toml`, as before.
