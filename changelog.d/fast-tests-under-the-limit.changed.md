- Six tests that take 2 to 5 s each run with the end-to-end tests and no
  longer in the fast suite (`-m "not e2e"`): the two that derive every
  tile of `benes_32x32`, the three that start the program at each of its
  entry points, and the one that reads a GDS again in a process of its
  own. The fast suite had reached its limit of 60 s on GitHub's runner.
