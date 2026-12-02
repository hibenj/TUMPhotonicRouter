- `scripts/test_baseline.sh` compares both pass counts with "equal" instead
  of "at least", and a test that errors in its setup is in the list of
  failures. A test that disappears now fails the check like one that fails.
