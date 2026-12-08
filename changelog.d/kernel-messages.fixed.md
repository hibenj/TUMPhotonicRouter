- The three messages for a missing kernel name `maturin develop --release`.
  Two of them still offered `cargo build`, which no longer makes the
  kernel importable since it is loaded from the installed module only.
