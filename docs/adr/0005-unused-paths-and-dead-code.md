# 0005: A path without a benchmark stays; code without a use goes

Date: 2026-12-01. Status: accepted.

## Context

The quality ratchet counts the named fallbacks that no pinned benchmark and
no test takes. Five were counted, and the count read like a list of code to
delete. Separately, the kernel held fields that no code wrote or no code
read.

## Decision

That no benchmark takes a path is not a reason to remove it. A path stays
when it has a role in the pipeline, and it gets a test that forces it.
Code that is kept is used as it is meant: a field has a writer and a
reader, a counter is incremented where its rule rejects, an error variant
is constructed where its case occurs. One without is removed, or the
missing half is the defect.

## Consequences

The count `fallbacks_never_taken` falls by tests, not by deletions. A
second way that silently returns a different quantity than the first (other
units, a coarser geometry) becomes a named fallback or an error
(`docs/PURPOSE.md` section 6).
