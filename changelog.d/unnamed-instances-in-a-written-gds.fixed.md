- The checks of a written GDS (`lengths`, `connectivity`, and both inside a
  run) find an instance that has no name in the file: it is known by the
  name the reader of a GDS circuit gives it, `<cell>_<x>_<y>` with
  `_A<angle>` and `_M` (`gds/instance_names.py`, one function for both).
  Before, a matched run on a GDS whose instances carry no name ended
  `ok=no` with "the file has no port ..." for every net at such an
  instance. Two unnamed instances of one cell at one place are reported
  as two instances of one name.
