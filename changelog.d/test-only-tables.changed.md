- `benchmark_metadata.load_benchmark_metadata` moved to
  `tests/fixtures/benchmark_tables.py`: only tests called it; `normalize_internal_delays`, which only it
  called, is removed. The
  router's module knows the three tables the router reads; the four
  constants of the Benes modules that only tests read
  (`TOPOLOGY_METADATA`, `NODE_DEPTHS`, `NODE_RANKS`, `EDGE_RANKS`) are no
  table names any more, so a name close to one of them is no longer
  refused as a misspelt table.
