- Five methods of the kernel's binding took `clearance_radius_cells` and
  discarded it (review finding `B4-14`):
  `route_port_corrected_centerline_checked_and_commit`,
  `route_port_corrected_centerline_checked`,
  `apply_checked_endpoint_corrections_and_commit`,
  `apply_checked_endpoint_corrections` and
  `centerline_port_corrected_checked`. The parameter is removed, and with
  it the field `EndpointClearance.radius_cells`, which only carried the
  value to the binding. A caller that still passes it gets a `TypeError`
  or, by position, shifted arguments.
