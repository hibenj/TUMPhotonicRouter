# 0014: A pinned result may move when the verification still holds

Date: 2026-12-14. Status: accepted. Supersedes the consequences of
record [0001](0001-order-of-goals.md); its order of the goals stands.

## Context

Record 0001 puts "the required cells keep their pinned numbers" second
among the goals and draws one consequence: a change that would move a
pinned number of the routed results for the sake of better routing or
run time "is not made on one's own: the work stops and the owner
decides". Record
[0012](0012-the-internal-delay-is-the-physical-length.md) is a case of
it: the real length of an MMI in the handwritten tables waited for
record 0013, because it moves pinned matching results.

Work that is planned moves pinned results by its purpose: the rework of
the path-length matching
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)) and
every improvement of the search. Each of them would stop for a question
whose answer is known beforehand when the result is better and the
checks pass.

## Alternatives

- **The owner decides every time, as record 0001 says.** Not chosen by
  the owner; the answer is below.

## Decision

Put to the owner on 2026-12-14 as a choice between two: improvements
that move pinned routed results may be made, with the numbers before
and after in the pull request, or the owner decides every time. The
owner: "ja klar. verbesseungen dürfen das routing verändern. es muss
halt nur funktionieren. also wenn unsere verifikation gut ist, dann
klar darf das routing sich verändern." (yes of course; improvements may
change the routing; it only has to work; so when our verification is
good, the routing may of course change), and right after: "wir müssen
hlat nur ischer sein, dass e snoch richtig funktioneirt" (we only have
to be sure that it still works correctly).

A change that improves the router may move pinned numbers of the routed
results without a question to the owner, when the verification shows
that the result still works.

## Consequences

- The order of the goals of record 0001 is unchanged. What ends is the
  stop for a result that is verified and not worse.
- The rules for a moved number are unchanged: it is re-pinned in the
  same commit, the commit says the old value, the new value and the
  reason in a `Pin:` paragraph (`CONTRIBUTING.md`), and a change that is
  expected to move a pinned number of the routed results has a design
  note (`docs/standards/DESIGN_NOTES.md`, section 1).
- [`docs/PURPOSE.md`](../PURPOSE.md), section 4, says this in place of
  the stop.

The three points below are the reading of the author of this record.
The owner did not say them, and a word of the owner changes them:

- "The verification" is the verdict of a run (`ok=yes`) for every
  required cell, as the full check takes it. What that verdict rests on
  and what it does not is in [`docs/PURPOSE.md`](../PURPOSE.md),
  section 2: the verifier measures polygons drawn again from the
  router's records, the acceptance of a matched group compares booked
  lengths, and nothing reads the written GDS back
  ([issue 55](https://github.com/hibenj/TUMPhotonicRouter/issues/55)).
  The owner's condition is "when our verification is good". A change
  whose effect lies where the verification does not look says in its
  pull request how the moved result was checked.
- "Improvements" does not cover a result that gets worse. A change
  after which a required cell has more crossings, or the same crossings
  and more length, or fails where it passed, is put to the owner with
  the numbers, as before this record.
- The pull request of a change that moves a number shows the numbers
  before and after for every cell that moved.
