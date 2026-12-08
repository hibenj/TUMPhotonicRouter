- The fallback `plm.meander_per_edge` is removed (owner, 2026-12-08). When
  the final meander sequence does not plan, the edges are still tried one
  by one; the result is taken only when an edge needed a same-edge split
  (`plm.meander_split`). No benchmark, no test and no request of a random
  search of 120,000 reached the removed case. A request that does ends as
  `no_candidate` with the reason "the meander sequence did not plan and no
  edge needed a split". The planner no longer reports the mode
  `rust_registered_per_edge_fallback`.
  The pin of the quality ratchet `fallbacks_never_taken` goes from 1 to 0.
