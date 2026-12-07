- The numbers this branch is held to are in a file of their own,
  `docs/routed_results.json`: crossings and GDS length of the 27 cells,
  each with the change that set them. `scripts/results/compare_paper.py`
  is now `compare_results.py` and reads that file; the gate and
  `experiments/table.py --pins` follow. `docs/paper_table_sources.json`
  holds the paper's numbers only: the seven `current` blocks moved to the
  new file with the same numbers (second slice of design note 0002).
