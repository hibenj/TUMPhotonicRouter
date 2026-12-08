- The fallback `plm.meander_split` is counted where its plan is taken. It
  was counted before the status of the final pass was read, so a split
  that was followed by a failing edge counted as taken although the
  result held no plan (review finding `B6-15`).
