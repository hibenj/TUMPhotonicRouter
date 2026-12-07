- `scripts/check.sh --full` runs the electrical suite (four heater
  benchmarks against their guardrails and
  `tests/baselines/electrical_suite_metrics.json`), and `docs/PURPOSE.md`
  section 3 lists it among what the router has to route (findings `A1-01`
  and `D3-02` of the review of 2026-12-02). The pin is rewritten without
  the comparison lists of the run that wrote it; no metric moves.
