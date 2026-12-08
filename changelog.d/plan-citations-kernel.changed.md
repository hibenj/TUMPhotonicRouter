- The comments of the kernel (`crates/`) no longer cite plan files under
  `.agent/`, which are not in the repository (issue 52, review finding
  `B3-02`): 75 places in 37 files. Each comment keeps its reason in its
  own words; parts that only told how the code came to be are removed.
  Four comments that named files which no longer exist, or a second
  caller that does not exist, are corrected.
