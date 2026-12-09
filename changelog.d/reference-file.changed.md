- The test that compares the Clements 8x8 circuit with LiDAR's reads a
  copy of LiDAR's file in `tests/data/lidar/` (source, link and MIT
  licence beside it) and no longer skips where no checkout of LiDAR lies
  next to the repository. It reads the file with the safe YAML loader.
