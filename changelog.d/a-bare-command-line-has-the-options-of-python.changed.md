- The options of a command line without flags are those of `FlowOptions()`
  field by field (issue 254): `flow_options_of` leaves
  `optical.ripup_reroute_config`, `electrical.electrical_config` and
  `obstacles.waveguide_clearance_um` open (`None`) where the flags say the
  default, as `FlowOptions()` does; the flow resolves them to the same
  values as before. `debug_timing` stays on on the command line and off in
  the call from Python, and a test names it as the one difference.
