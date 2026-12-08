# 0008: The meander fallback that nothing took is removed

Date: 2026-12-08. Status: accepted.

## Context

Decision [0005](0005-unused-paths-and-dead-code.md) keeps a named fallback
that no benchmark takes and asks for a test that takes it; its consequence
says that the count `fallbacks_never_taken` falls by tests, not by
deletions. On 2026-12-08 one fallback was left in that count:
`plm.meander_per_edge`. When the final meander sequence did not plan, the
kernel tried the edges one by one, and the result was taken when every
edge planned alone as one meander.

No benchmark took it. No test took it, and none could be written: no
request was known that reaches the case. A random search of 120,000
requests (two or three edges, random static cells, one to three endpoint
insets, 2026-12-01) found none, while the same loop's same-edge split
planned 22,000 of them.

## Alternatives

- **Keep it, as 0005 asks, until a test takes it.** Not chosen: without a
  request that reaches the case there is no test to write, and the count
  would stay at 1 with no way to bring it down.

## Decision

`plm.meander_per_edge` is removed. This is an exception to the
consequence of 0005, for this fallback, on the facts above. The rule of
0005 stands for every other named fallback.

## Consequences

- The edges are still tried one by one after a failed sequence, because
  the same-edge split needs it. The result is taken only when an edge was
  split. A request in which every edge plans alone ends as `no_candidate`
  with the reason "the meander sequence did not plan and no edge needed a
  split" (`ARCHITECTURE.md` 2.17). The case is not proven impossible.
- `fallbacks_never_taken` is 0.
- What the router does when no meander candidate is found is looked at in
  the rework of the path-length matching
  ([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)).
  Decision 13 of 2026-11-05, a reroute as feedback, was withdrawn on the
  same day ([`EARLIER.md`](EARLIER.md)).
