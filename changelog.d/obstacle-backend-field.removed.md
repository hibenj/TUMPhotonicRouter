- The field `backend` of `StaticObstacleMapData` is removed. It was
  written at every place the map is built and read by no code (review
  finding `B4-03`).
