# 0003: The final crossing repair is a step of the pipeline

Date: 2026-12-01. Status: accepted.

## Context

After routing, `routing/verify_repair.py` checks the realized crossings and
rips up and reroutes the nets of an illegal one, for up to twelve rounds
(`docs/ARCHITECTURE.md` section 2.11; the named fallback
`routing.final_crossing_repair`). What stays illegal ends the run in the
realization. On 2026-12-01 no paper cell, no path-length benchmark and no
private circuit took the repair. The kernel is meant to produce no crossing
its own commit rejects (invariant 10.7), so the repair could also be read
as a mask over a kernel bug.

## Decision

The repair stays as a step of the pipeline, and it gets a test that forces
it.

## Consequences

The repair is not removed for being unused. A run that needs it is still
visible: the fallback is counted and the logic harness reports it per
benchmark. An illegal crossing the repair cannot fix ends the run, as
before.
