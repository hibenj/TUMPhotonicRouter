- The pitch check of the tile array is removed. It read a key that nothing
  sets (`min_pitch_um`), so its bound was 0; the evaluator that chooses the
  structure refuses a band whose pitch is under `column_pitch_um` before
  the array is built (review finding `B4-01`).
