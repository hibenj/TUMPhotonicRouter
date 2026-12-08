- The quality ratchet's two counts of the kernel (`rust_missing_docs`,
  `rust_too_many_lines`) have a test that plants a violation of each in a
  small crate and expects the count to rise (review finding `C2-05`).
  `rust_lint_counts` takes the crate to check for that.
