- A search that finds no route says why (`RouteSearchStats::failure`, a
  `SearchFailure`): no route exists on the whole map, the last window was
  exhausted, the budget or the time ran out, the first path crosses itself,
  or the request was refused. Nothing reads the reason yet but the tests.
