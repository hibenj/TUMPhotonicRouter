- A run ends with one of four exit codes besides 0, named in `cli.py`
  (issue 51, decision 0022): 1 the result is not in order, 2 a wrong
  input, 3 a net without a route, 70 an internal defect. A result the
  verifier refuses before the GDS is written ends with `error:
  <message>` and exit code 1 without a traceback
  (`flow_verification.ResultRefusedError`, a `RuntimeError`). An error
  of no named class keeps its traceback, gets one more line `internal
  error: <Type>: <message>` and ends with exit code 70 instead of 1.
