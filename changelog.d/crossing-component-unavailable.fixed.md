- A run with crossings ends with an error when the crossing component
  cannot be built. Before, the crossing plan went on with a half size of 0
  and the realization placed no component and wrote
  `crossing_component_unavailable` into a field nothing read; the field
  `realized_crossing_component_error` is removed (review findings `B6-13`,
  `B6-08`).
