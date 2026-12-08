- `cargo doc` of the kernel builds without a warning: nine links of doc
  comments pointed at private items, which the generated reference cannot
  show. `scripts/lint.sh` and the CI build the reference with warnings as
  errors.
