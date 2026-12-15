- A run in which a net finds no route ends with one line on standard
  error (`error: No route found for ...`, the text as before), no
  traceback, and exit code 3 instead of 1 (issue 51). The error is
  `routing.dispatch.NoRouteError`, a `RuntimeError`. `NoRoomAtChipEdgeError`
  is its subclass now, so a port that faces the chip edge ends the run
  with exit code 3 too, no longer 1. When the bounding boxes of the net's
  two instances overlap, one more line names the overlap. The logic
  harness tells `routing.net_not_routed` by the class, not by the text.
