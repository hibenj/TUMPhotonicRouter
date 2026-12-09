- The four checked endpoint corrections of the kernel's router take an
  `EndpointCorrectionRequest` (net, width, core radius, opened and exempt
  cells, the two port positions) in place of eight arguments each; their
  four exceptions from the limit of seven arguments are gone (design note
  0003, slice 2).
