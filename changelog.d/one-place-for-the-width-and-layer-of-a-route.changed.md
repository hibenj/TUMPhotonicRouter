- The width of a route and the layer of its polygons are said in one
  place, `routing_layers.ROUTE_WIDTH_UM` (0.5) and `ROUTE_LAYER` ((1, 0)),
  instead of in eight (issue 241). No value changes and neither is a
  setting; `verify.gds_lengths.ROUTE_LAYER` is now that same object.
