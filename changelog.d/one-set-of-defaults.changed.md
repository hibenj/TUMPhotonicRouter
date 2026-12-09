- `FlowOptions()` has the defaults of the command line. Five differed:
  crossings are allowed, the heaters are obstacles with 10 um clearance,
  a route attempt may expand 5,000,000 states (was 500,000) and the
  routing window scale is 0.05 (was the kernel's 0.35). A caller from
  Python that relied on an old default sets it by name.
