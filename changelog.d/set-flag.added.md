- `--set <group>.<field>=<value>` on the command line sets any setting
  of the routing configuration by its path in `docs/CONFIGURATION.md`,
  and wins over the benchmark's `[config]` table and the environment. A
  name that is no setting is refused, with the closest names. A run
  prints every setting that differs from its default (design note 0004,
  slice 3).
