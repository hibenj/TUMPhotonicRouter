# 0002: What the router is not for

Date: 2026-12-01. Status: accepted.

## Context

`README.md` already says that the schematic arrives placed, that there is
no stable API or versioned release, and that routes run on a grid with
eight headings and one bend radius. Three further things could reasonably
be goals and were undecided.

## Decision

These are not goals of the project:

- placement: the router does not move an instance;
- a stable API or a versioned release;
- routing off the grid;
- routing optical nets on more than one layer;
- a general design-rule check beyond the router's own verifier;
- a layout framework other than gdsfactory.

## Consequences

Code is not generalised towards one of these, and a design that would only
pay off for one of them is not a reason for a change. Heater wiring on a
metal layer stays a goal: it is electrical routing, not optical routing on
a second layer.
