- The invariants of `docs/ARCHITECTURE.md` section 10 name what checks
  them, and say where nothing does. Those a search of the sources can
  decide are tests (`tests/test_architecture_invariants.py`): no read of
  the environment in the kernel or outside the configuration modules, no
  write of the obstacle map in a search, one batch entry point, no `pyo3`
  in the kernel, no command line in a stage, no import of the electrical
  router in an optical stage. The first of them was false: the search read
  `PHOTONIC_ROUTER_WINDOW_REACHABILITY_DIAG` from the environment. It is
  now the configuration field `diagnostics.window_reachability_diag`, set
  by the same variable through the overlay.
