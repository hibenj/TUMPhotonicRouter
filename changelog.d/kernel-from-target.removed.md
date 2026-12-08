- The kernel is the installed module `photonic_router._rust` and nothing
  else. A library found under `target/` was loaded when the import failed,
  without a word, and could be a build of another state of the sources
  (review finding `B6-06`). After a change under `crates/`:
  `.venv/bin/maturin develop --release`.
