- A route that runs through a waveguide of another component close in
  front of a port is reported and the run ends `ok=no` (issue 179). The
  verifier accepted every overlap with a component inside a box around a
  route's two ports, whichever component it was, and every overlap of at
  most 2 um2. Inside the box only the shapes of the port's own component
  are accepted now, and anything else a route covers of a component is an
  error of the code `waveguide_obstacle_overlap` above 0.01 um2; the
  report names the component touched (`obstacle_instances`) next to the
  layer, the area and the place. The public benchmarks measured for this
  (21 circuits, 2,761 nets) need no such overlap and verify as before. A
  circuit whose routes clipped a foreign component by a fraction of a
  square micron and passed now fails; the router does not yet route
  around a waveguide that close to a port.
