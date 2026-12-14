- A routed record's centre line and its length are written together by
  one function, `with_centerline` (`records/route_records.py`): the
  checked correction, the fan-out stub merge, the target stub, the
  unchecked correction and the crossing-aware correction call it, and the
  length is `polyline_length_um` of the points stored. The checked
  correction took the kernel's `total_length_um` before, three places
  asked the kernel through a router, one summed in Python with
  `math.hypot`. `polyline_length_um` moved from
  `verify/endpoint_correction.py` to `records/route_records.py` and sums
  in the kernel's arithmetic, so the four places that had the kernel's
  value keep it to the last bit; the target stub's length moves by one
  unit in the last place on some nets (at most 1.1e-13 um, on 5 of the
  102 nets with a target stub of `multiportmmi_8x8` and
  `multiportmmi_16x16`). `kernel_centerline_length_um` is gone;
  `append_centerline_points` moved to `records/route_records.py`.
  `RouteBookkeeping.record_route` still stores a line beside a length
  its caller names.
- `RustRouteDebugArtifacts.routed_edge_lengths_um` and its writer
  `routed_edge_lengths_from_records` are removed: nothing read the field.
