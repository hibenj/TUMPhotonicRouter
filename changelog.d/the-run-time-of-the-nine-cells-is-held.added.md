- The paper gate holds the run time of its nine cells: on the machine of
  the pin the sum of their routing-loop times is at most 15 % above its
  pinned value (the block `run_time` of `docs/routed_results.json`), and
  their count of search attempts is the pinned one on every machine. A sum
  above the limit is run again, up to three runs, and the smallest counts.
  An archived run records its peak memory, which the gate prints and does
  not judge (issue 50).
