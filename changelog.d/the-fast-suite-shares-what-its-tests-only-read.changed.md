- The fast suite (`pytest -m "not e2e"`) takes 40.0 s instead of 47.7 s on the
  development machine (issue 281): four tests share one parse of the package's
  sources, three tests of the crossing tiles share one derivation per circuit,
  four tests of the GDS writer share one written copy per circuit, and the
  comparison of the Rust stub, which `scripts/lint.sh` and the workflow run as
  a step of their own, runs with the end-to-end tests.
