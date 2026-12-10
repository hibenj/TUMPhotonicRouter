- A circuit is read in one place, `photonic_router/circuits/`: `find_circuit`
  reads the defaults of its run without building anything, `read_circuit`
  gives the `Circuit` (schematic and the tables of the path-length
  analysis). `flow.load_benchmark` is removed, `flow.route_schematic` is
  `flow.route_circuit(circuit, config, options)`, and the optical stage
  receives the tables instead of loading them by name (design note 0008,
  slice 1). No routed result changes.
