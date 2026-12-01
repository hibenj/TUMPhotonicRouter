# 0001: The order in which the goals win a conflict

Date: 2026-12-01. Status: accepted.

## Context

A change can serve one goal at the cost of another: a faster search that
moves a pinned length, a cleaner function that costs run time. Without an
order every such change needs a question.

## Decision

When goals conflict, the earlier one wins:

1. A result is correct, or the run says it is not: zero verifier errors or
   a reported failure.
2. The required cells keep their pinned numbers.
3. Quality of the routing: fewer crossings, then shorter waveguides.
4. Run time.
5. Code a second person can read and change.

## Consequences

A change that would move a pinned number of the routed results (goal 2) for
the sake of goal 3 or 4 is not made on one's own: the work stops and the
owner decides, as before this record. When the owner agrees, the number is
re-pinned in the same commit with the reason (`CONTRIBUTING.md`, "The two
gates").
