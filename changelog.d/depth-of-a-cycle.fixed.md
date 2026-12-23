- The depth of an instance in a circuit whose nets form a cycle (a ring, a
  feedback loop, a net from an instance to itself) no longer depends on the
  names of the instances: the instances of a cycle share one depth, one
  more than the deepest instance that feeds the cycle from outside
  (`records/route_order.py`, `depth_by_node_from_jobs`). Before, the member
  whose name sorted first was the deepest, so renaming an instance could
  change the order in which the nets are routed. A circuit without a cycle
  gets the depths it had (50 public benchmarks, the 5 private circuits and
  61 of the 62 generated circuits have none; the one with a cycle,
  `random-15`, keeps its net order). Found by the logic pass of issue 239.
