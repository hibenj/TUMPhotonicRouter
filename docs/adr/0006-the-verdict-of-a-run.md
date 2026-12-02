# 0006: The verdict of a run is one field

Date: 2026-12-02. Status: accepted.

## Context

`docs/PURPOSE.md` section 2 calls `verifier_errors=0` in the SUMMARY line
the verdict of a run. The review of 2026-12-02 (findings `B1-03`, `A1-01`,
`B6-16`) found that this field counts the photonic verification only. A
heater whose pad wire fails gives `electrical_ok=no` and an exit code of 0;
a run without routed records skips the verification, prints `-` and ends
with 0. The first goal of the project (decision 0001) is that a result is
correct or the run says it is not, and a run says it with four fields that
have to be read together.

## Alternatives

- **Four named parts.** The code stays; `PURPOSE.md` says the verdict is
  the four fields (photonic, crossings, matching, electrical) and every
  check reads all four. Nothing breaks. Not chosen: whoever reads one
  field, a script or a person, still misses the other three, and the exit
  code still says "fine" for a heater without a wire.
- **The exit code only**, without a new field. Not chosen: the SUMMARY
  line is what the scripts and the reports keep, and a run that is read
  later from its log has no exit code.

## Decision

A run has one verdict. The SUMMARY line gets a field that is good only
when the photonic verification, the crossing report, the path-length
matching and the electrical routing are all in order, as far as the run
asked for them; the exit code of the run follows this field.

A group of paths that the benchmark declares as left unmatched does not
make a run bad. It is still counted and shown (`plm_over_tolerance`).

## Consequences

A run that ends with an exit code of 0 today can end with another one: a
heater without its wire, a run in which nothing was verified. Scripts that
decide by `verifier_errors` or by the exit code are moved to the new field
in the same change. How the field is computed, what moves and in which
slices is the design note
[`../design/0001-the-verdict-of-a-run.md`](../design/0001-the-verdict-of-a-run.md).
`PURPOSE.md` section 2 is brought up to this record when the field exists.
