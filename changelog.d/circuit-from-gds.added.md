- A circuit can be given as a GDS that gdsfactory wrote:
  `python routing_flow.py chip.gds`, with the nets in a SPICE netlist
  `chip.cir` beside it and, if wanted, the flags and settings in
  `chip.toml` (decisions 0009 and 0010, design note 0009). The
  components keep the shapes and ports the file holds, on every layer;
  no function of a PDK is called, so a cell of the user's own script is
  read like any other. The nets are declared in the order in which they
  first appear on the instance lines of the netlist (the order the flow
  routes nets of one depth in), and each points from the port the light
  leaves by to the port it enters by, for the kinds of component the
  router knows. A GDS declares no tables for
  the path-length matching yet.
