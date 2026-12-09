- The history a commit adds to its cells ends with the batch that set it. The
  increment was documented as "reset to 0 when the batch finishes" and was
  never reset, so a single route committed after a batch (the binding's
  `route_and_commit`, a corrected endpoint route) still added history. No
  pinned result moves.
