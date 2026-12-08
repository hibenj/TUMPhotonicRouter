- The workspace no longer allows `clippy::too_many_arguments` and
  `clippy::type_complexity` for all Rust code. The 36 places that relied
  on the two allows carry an `#[expect]` with a reason, so a new function
  with more than seven arguments or a complex tuple type fails the lint
  (rule 5.2 of `docs/standards/CODING.md`, issue 49).
