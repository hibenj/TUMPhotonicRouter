- `.github/workflows/wheels.yml` builds a wheel for Linux (x86_64), macOS
  (arm64 and x86_64) and Windows (x86_64), by hand or for a tag of a
  version, and holds each to the installation check where it was built.
  The wheels are artifacts of the run; nothing is published (issue 221).
- `scripts/check_installation.py` is the installation check in Python,
  with the standard library alone, and takes a built wheel (`--wheel`);
  `scripts/check_installation.sh` calls it. It prints what the routed
  layout draws per layer, to hold two platforms to each other.
