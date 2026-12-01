# 0004: The statistics a run reports are not an interface

Date: 2026-12-01. Status: accepted.

## Context

The search statistics, the batch timings and the repair trace reach Python
as dictionaries, and `scripts/benchmark_photonic.py` prints tables from
them. Four counters, three timings and six trace fields were never written
by the kernel and were always 0, `None` or empty. Removing them changes
what a run prints.

## Decision

No script outside the repository reads these keys. A statistic the kernel
does not write is removed, with its key and its column.

## Consequences

The keys of the statistics may change with the code. A change is recorded
in `CHANGELOG.md`. The SUMMARY line of a run is a different matter: it is
documented in `README.md` and the reproduction scripts read it.
