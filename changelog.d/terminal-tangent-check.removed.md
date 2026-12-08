- The method `realize_route_polygon_from_planned_auto_meander` of the
  kernel's binding is removed. Its only caller was a branch of the
  realization that could not be reached: a record without a corrected
  centerline raises before it (review finding `B4-12`). The kernel
  function that checks the direction of the two ends of a centerline is
  named `validate_terminal_tangents`; it was named for inserting stubs,
  inserted none, and took a length it did not use.
