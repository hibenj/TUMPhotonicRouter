# Design notes

Status: **adopted by the repository owner on 2026-12-03.**

A design note is written before a change that alters how a stage works or
how stages are connected, and is agreed before the first slice is cut. It
says what the change is for and why it is built this way and not another,
at the time when changing course is still cheap. What the code is for in
general is [`../PURPOSE.md`](../PURPOSE.md); a decision of the owner that
comes out of a note is a record under [`../adr/`](../adr/README.md).

## 1. When a note is needed

- A new stage, a new way through a stage (a strategy, a fallback), or an
  interface between stages.
- A change that is expected to move a pinned number of the routed results.
- A change that spans more than one pull request.

Not needed: a slice that splits, renames, removes or documents without
changing what a stage does. A note that would only repeat the code, with
no choice between alternatives in it, is not written.

## 2. What it holds

One file, `docs/design/NNNN-short-title.md`, one to three pages:

1. **Context**: the state of the code and the finding or wish that starts
   the change, with file and section.
2. **Goals and non-goals**: what the change achieves and what it leaves
   alone on purpose, each tied to a goal of `PURPOSE.md` section 4.
3. **Design**: the mechanism in prose, the interfaces it adds or changes,
   and which stage owns what. No copy of code that will exist anyway.
4. **Alternatives considered**: each with the reason it was not taken,
   measured by the goals of point 2.
5. **Effect on the pins**: which pinned numbers could move, and how it is
   shown that they do not, or why they may.
6. **Checks**: the statement of the logic harness, the test or the measure
   of the quality ratchet that will hold the new property.
7. **Slices**: the pull requests in order, each self-contained
   ([`CHANGES.md`](CHANGES.md)).

## 3. Its life

An idea for a later piece of work, whose changes are not yet known, is an
issue with the label `idea`: what exists today, the wish, the sources and
the open questions. It is not a pull request, which would say that the
changes are known. The note is written from the issue when the work
starts, and names it.

A note is a proposal until the owner agrees; the note says which of the
two it is, with the date. A direction the owner gave without choosing
between alternatives is written into the note as the current state, with
its date, and is no decision record
([0011](../adr/0011-a-decision-is-an-explicit-choice.md)). When the change is merged the note is marked
*implemented* and `ARCHITECTURE.md` describes the result; the note is kept
as the record of why, and is not kept in step with later changes.

## 4. Sources

- "Design docs at Google" (Malte Ubl): context and scope, goals and
  non-goals, the design, alternatives considered; no note where there is
  no trade-off.
- arc42, sections 4 and 9: motivate what was decided and why; document
  the rejected alternatives and the criteria.
- Michael Nygard, "Documenting architecture decisions": a decision without
  its motivation can only be accepted blindly or changed blindly.
