- The measure `untyped_dict_annotations` of the quality ratchet (rule 4.3)
  also counts `Mapping[str, object]`, `Mapping[str, Any]` and the same as a
  `MutableMapping`. The pin moves from 188 to 286: no code changed, 98
  annotations were not counted before. On 2026-12-01 new helpers had been
  typed with `Mapping` after the count had risen, which kept the count and
  did not serve the rule.
