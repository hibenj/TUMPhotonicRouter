# A file of the LiDAR router

`clements_8x8.yml` is a copy of the
[file of the same name](https://github.com/ScopeX-ASU/LiDAR/blob/main/src/picroute/benchmarks/clements_8x8/clements_8x8.yml)
of [LiDAR](https://github.com/ScopeX-ASU/LiDAR) (ScopeX@ASU), the
reference router the paper compares with, taken unchanged from its first
commit (`8fba0ce`). LiDAR is under the MIT licence; its text is `LICENSE` in this
folder.

The file holds the placement of the Clements 8x8 circuit as LiDAR reads
it. `tests/test_clements_benchmark_alignment.py` compares the layout
that `benchmarks/clements_8x8.py` builds with it, so that both routers
are given the same circuit.
