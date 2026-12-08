- `PortFootprints.dense_lateral_windows` and its margin, which was always
  0, are removed. Every port that had a window also had an owner group,
  and the owner group was read first, so no run consulted a window
  (review finding `B4-05`).
