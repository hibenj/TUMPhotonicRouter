# 0022: A run ends with one of four exit codes besides 0

Date: 2026-12-15. Status: accepted.

## Context

Exit code 1 meant four things: a result that is not in order, a net
without a route, a wrong input and any defect of the router. The
inventory of issue 51 ran fifteen inputs through the command line: an
unknown port, an unknown instance, three kinds of net without a route
and a `build_schematic()` that raises all ended with a traceback and
exit code 1, a wrong `--set` with one line and exit code 1, and only a
circuit that cannot be read or a wrong flag with exit code 2. 169 of the
259 raise sites of the package raise a bare `ValueError` or
`RuntimeError`, so a caller could not tell the ends apart by type either.

## Alternatives

- **Convert all 169 bare sites.** Not chosen: large, and most are
  preconditions no input reaches.
- **One base class over all errors of the router.** Not chosen:
  `CircuitError` is no `RuntimeError`, and a common base buys nothing a
  caller asked for.
- **A field `end=` in the SUMMARY line.** Not chosen: it changes a line
  that scripts and pins parse.
- **Tell the ends apart by the text on standard error only.** Not
  chosen: a caller would parse prose.
- **Leave defects at Python's exit code 1 and move "not in order" to
  another code.** Not chosen: it changes a documented code (decision
  [0006](0006-the-verdict-of-a-run.md)).
- **Make `CircuitError` a `ValueError`.** Not chosen: existing `except
  ValueError` blocks would start to swallow it.
- **Refuse overlapping components before routing.** Not chosen: a frame
  around the die overlaps on purpose.

## Decision

The repository owner adopted this proposal on 2026-12-15 (recorded at issue 51).

A run that is not in order ends with one of four exit codes, named in
one place (`EXIT_...` in `python/photonic_router/cli.py`):

| Code | The end | Errors | Standard error |
| --- | --- | --- | --- |
| 1 | the result is not in order | `RunNotInOrderError`, `MatchingFailedError`, `ResultRefusedError` | `error: <message>` |
| 2 | a wrong input | `CircuitError`, `CircuitContentError`, a wrong flag (argparse), a wrong `--set` | `error: <message>` |
| 3 | a net finds no route | `NoRouteError`, `NoRoomAtChipEdgeError` | `error: <message>` |
| 70 | an internal defect | every other error | the traceback, then `internal error: <Type>: <message>` |

The SUMMARY line and its field `ok=` are unchanged: the verdict stays
one field (decision 0006), and the kind of end is told by the exit code
and the line on standard error. The new classes are subclasses of the
types raised before (`NoRouteError` and `ResultRefusedError` of
`RuntimeError`, `CircuitContentError` of `CircuitError` and
`ValueError`), and the messages keep their text.

## Consequences

- A caller that tests "0 or not" sees no change. One that tested for 1
  finds a net without a route at 3, an unknown instance or port and a
  wrong `--set` at 2, and a defect at 70.
- Every `except RuntimeError` or `except ValueError` and every caller of
  `route_benchmark` from Python gets the errors it got before.
- `cli.run_as_program` holds the only `except Exception` that ends the
  program, an exception to rule 4.9 of `docs/standards/CODING.md`. It
  does not catch `KeyboardInterrupt` or `SystemExit`.
- The bare raise sites stay as they are. An input that reaches one of
  them ends as a defect (70) until the site gets a named class: a wrong
  `--grid-size-um`, a circuit that activates no PDK and a failed
  endpoint correction on a sensible input are such cases today.
