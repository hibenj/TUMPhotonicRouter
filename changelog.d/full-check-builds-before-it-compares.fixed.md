- `scripts/check.sh --full` builds the kernel before its fast stage.
  The fast stage compares the generated `_rust.pyi` with the built
  kernel, so on a commit that changes the kernel's interface the full
  check ended with "_rust.pyi is out of date" before it had built.
