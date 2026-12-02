- The exit code of a run follows its verdict (decision 0006, slices 3 and
  4 of `docs/design/0001-the-verdict-of-a-run.md`). A run that finishes
  without an error and whose SUMMARY line says `ok=no` ends with
  `flow.RunNotInOrderError`, raised after the line is printed and the GDS
  is written; `routing_flow.py` and `python -m photonic_router` turn it
  into exit code 1 with one line on standard error. Until now a heater
  without its wire, or a run in which nothing was verified, ended with 0.
  No pinned benchmark and no private circuit is such a run.
  `flow_stats.parts_not_in_order` names what is not in order.
  `docs/PURPOSE.md` section 2 names `ok=yes` and the exit code as the
  verdict where it named `verifier_errors=0`. `tests/test_run_exit_code.py`
  is new (python 1028 to 1033).
