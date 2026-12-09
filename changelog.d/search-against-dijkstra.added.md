- A test compares the A* search with the Dijkstra engine on 3,600 random maps:
  with each of the three heuristics it finds a route of the cheapest cost
  wherever one is found. A search whose first path to the goal crosses itself
  returns no route; that reason now has a name (`RouteRefusal::CrossesItself`)
  and a counter (`RouteSearchStats::self_crossing_refusals`), and a test holds
  one such case.
