- A route that the crossing judgement refuses after its commit is taken
  back with all it added: its long-straight congestion marks and its
  history are added only once the route is kept. Before, they stayed on
  the map for a route no net had, and every later net paid for them. A
  simple route that is refused is now followed by the search in the same
  call (first try, after a rip-up, braid pass) and is no failed attempt;
  when that search fails too, its error ends with the reason of the
  refusal. All 27 paper cells keep their crossing
  counts with 0 verifier errors; five lengths fall by 8 to 16 um
  (`benes_16x16_flat` guided, `multiportmmi_8x8` discover and guided,
  `multiportmmi_16x16` discover, `multiportmmi_64x64` discover), and the
  nine gate cells need 986 search attempts, before 1004
  (`docs/design/0013-a-rollback-takes-back-all-a-commit-added.md`).
