- `docs/standards/CHANGES.md`: a pull request that changes what a run does
  with a circuit (refuses what routed before, turns a warning into an
  error, closes cells) starts with what `main` does today: the touched
  benchmarks and, where present, the private circuits are routed on `main`
  and their warnings read before the rule is fixed; a case only a private
  circuit shows gets a public stand-in as a test. Reason: issue 187, step
  2.
  The pull request template asks for that baseline, and question 3 of
  the review by Claude reports a description without it as a finding.
