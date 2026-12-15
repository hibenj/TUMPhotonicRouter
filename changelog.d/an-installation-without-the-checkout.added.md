- `scripts/check_installation.sh` builds the wheel, installs it into a
  fresh environment outside the checkout and routes a small circuit of
  one's own there; the full check on GitHub runs it. An installed package
  no longer writes matplotlib's files beside itself (they went into
  `lib/python3.12/build/` of the environment) and no longer puts a
  `python/` folder that does not exist on the import path (issue 56).
