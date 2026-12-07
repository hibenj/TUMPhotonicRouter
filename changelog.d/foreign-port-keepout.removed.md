- The flag `--foreign-port-keepout-cells`, the setting
  `foreign_port_keepout_cells` and the keep-out it switched: a static
  block over each port's access footprint that only the port's own net
  could open and that was lifted once the net was routed. The value had
  become an on/off switch; with it on or off, nine paper cells, two
  path-length cells and five private circuits routed the same. The
  kernel's route job loses `foreign_keepout_cleanup_cells`. A benchmark
  file or a command line that still names the flag is refused (finding
  `B4-04` of the review of 2026-12-02).
