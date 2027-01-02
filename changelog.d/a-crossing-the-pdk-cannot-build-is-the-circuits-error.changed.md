- A run with crossings whose PDK cannot build the crossing component ends
  with exit code 2 and one line `error: the crossing component cannot be
  built with the active PDK ...`, as every circuit that cannot be taken as
  given; it ended with exit code 70, a traceback and `internal error:`
  (issue 181). The sentence no longer carries gdsfactory's list of every
  layer of the PDK. The error is `circuit_error.CrossingNotInPdkError`, a
  `CircuitError` and, as before, a `RuntimeError`.
