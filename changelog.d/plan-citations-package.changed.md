- The comments and docstrings of the package and of the tests no longer
  cite plan files under `.agent/`, which are not in the repository (issue
  52, review finding `B3-02`): 55 places in 26 files. Each keeps its
  reason in its own words; parts that only told how the code came to be
  are removed. Five comments that said something the code does not are
  corrected.
