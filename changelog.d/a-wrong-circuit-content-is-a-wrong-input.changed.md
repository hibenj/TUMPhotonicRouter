- A circuit whose nets cannot be ends the run with one line on standard
  error, no traceback, and exit code 2 instead of 1 (issue 51): a net at
  an instance or a port the layout does not have (the line now names the
  net), and a port that is an end of two nets, which is refused before
  routing instead of ending as `No route found ... Negotiated repair did
  not converge`. The error is `circuit_error.CircuitContentError`, a
  `CircuitError` and a `ValueError`. A `--set` with an unknown setting or
  a value that does not fit ends with exit code 2 instead of 1, the text
  as before.
