- Design note 0010, a yardstick for path-length matching: lengths
  measured in the written GDS (the length part of issue 55) and eight
  cases to measure the matching on, the seven after ELITE and
  `cascade_16_folded_compact` at 700 um. Decision records 0015 (the
  written GDS is checked in every run with matching, and the result
  counts for `ok`), 0016 (ELITE's files vendored as they are, read by a
  builder) and 0017 (a yardstick table with a pinned state per case, no
  failing gate). No code changes with them.
