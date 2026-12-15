- Nine yardstick cases for path-length matching, each with a pinned
  state (design note 0010, section 4; decisions 0016 and 0017). Seven
  circuits after the cases of ELITE (<https://github.com/O-EDA/ELITE>,
  commit `85183b6`): `benchmarks/elite.py` builds `elite_opa4`,
  `elite_opa9`, `elite_opa16`, `elite_odl6`, `elite_bba8a`, `elite_bba8b`
  and `elite_bba14` from ELITE's own `path.yml`, which lie unchanged under
  `benchmarks/data/elite/` with ELITE's licence (BSD 3-Clause) beside the
  paths it committed. Taken over are the pins, the box, the obstacles,
  the radius, the width, the one group and the delays of ODL6; not its
  absolute target, its grid or its sharp-corner length, so the circuits
  are cases after ELITE and a length here is not comparable with one of
  ELITE. The eighth case is `cascade_16_folded_compact_700`, the compact
  fold at the column pitch of 700 um; the ninth is
  `heater_s_mod_netlist_order`, `heater_s_mod` with its nets in the order
  of its netlist. None of them has to route: they are in neither
  `plm_baseline.sh` nor `REQUIRED_CELLS`. `scripts/results/plm_yardstick.sh`
  routes them, `plm_yardstick_table.py` reads the state of each from the
  exit codes and verdicts of its run and of a run without matching, and
  `plm_yardstick_gate.sh` compares with the new `docs/plm_yardstick.json`.
  Pinned on 2026-12-15: matched `elite_bba8a` and `elite_bba14`; routed
  and not matched `elite_opa4`, `elite_opa9`, `elite_odl6` and cases
  eight and nine; not routed `elite_opa16` and `elite_bba8b`.
  `tests/baselines/logic_findings.json` gains the 27 entries of the nine
  modules, and the 21 errors of the seven cases that do not work are
  named as known with issue 40. No existing pinned number moves.
  `docs/reproduction/PLM_YARDSTICK.md` has the rest.
