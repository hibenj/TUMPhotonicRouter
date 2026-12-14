- A run no longer replaces the active PDK to build a crossing. Before,
  when the active PDK could not build the crossing component, the generic
  PDK was activated without a word and the run went on in it; a run under
  a PDK with two layers ended `ok=yes` with the generic PDK active. Now
  such a run ends with an error that names the active PDK, gives the
  reason gdsfactory gave and names the way out (`--crossings false`, or a
  PDK that has what the crossing is built from). The generic PDK is still
  activated when no PDK is active at all.
