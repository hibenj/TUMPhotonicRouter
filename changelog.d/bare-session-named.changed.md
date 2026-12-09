- The options of a routing session (`routing/options.py`) say what their
  defaults are: the bare session of the routing layer (no crossings, no
  heater obstacles, 500,000 expansions, no search window scale), not the
  defaults of a run, which are the ones of `FlowOptions`. A test names every
  option the two records differ in, so a new difference fails.
