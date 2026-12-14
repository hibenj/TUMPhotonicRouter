- Two ports closer than a grid cell route wherever their component sits
  on the grid (issue 172). The two inputs of `mmi2x2` are 1.25 um apart;
  on the 2 um grid their endpoints share a cell and are spread over two
  lanes. The lanes always began in the shared cell, and for 0.375 um of
  every 2 um of height the lower port got a lane that the hand-off gives
  to the upper one, so its net could open no cell in front of it and the
  run ended with "No route found". The lanes are now the run that breaks
  the hand-off's rule least and, among such runs, lies nearest to the
  ports; two ports alone in front of their face each get a lane of
  their own. Close ports of a
  component with fewer than three connected ports move to the nearest
  lanes as well. `heater_single` routes for the first time; its three
  known errors leave the pin of the logic findings.
