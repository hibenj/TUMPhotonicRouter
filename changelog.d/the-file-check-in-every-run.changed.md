- Every run that writes a GDS reads the file back and checks the circuit in
  it (`verify/gds_connectivity.py`, decision 0023): every net connected
  from port to port, nets meeting only in a crossing, no route on a
  foreign component, no route shape of no net. The run prints one line
  `gds connectivity check: ...`, a finding is a warning and turns the
  verdict to `ok=no` ("the written GDS does not hold the circuit: ...",
  exit code 1), and `build/verification/<benchmark>_gds_verification.json`
  holds the result under `connectivity`, beside `lengths` in a run with
  matching; a run without matching now writes that file too. The SUMMARY
  line is unchanged. A run is longer by the check: 0.13 s on
  `benes_4x4_flat`, 12 s of 38 s on `benes_32x32_flat` with tiles.
