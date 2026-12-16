- A circuit read from a GDS whose top cell draws on the route layer (1/0)
  itself no longer ends `ok=no` with "a polygon of the route layer ...
  belongs to no net": the check of the circuit in the written file reads
  those shapes from the given file and takes them as part of the
  circuit. A route that lies on one or touches it is reported
  (`route_on_instance`), and so is every other stray shape of the route
  layer, as before. The command `connectivity` does the same when its
  circuit is a `.gds`.
