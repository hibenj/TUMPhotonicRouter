- CI runs `scripts/check.sh --full` as a job of every pull request (the
  end-to-end tests, the nine paper cells, the two path-length cells, the
  electrical suite; about 25 minutes). The nightly run of the nine paper
  cells is removed (design note 0005, review finding `D3-01`).
