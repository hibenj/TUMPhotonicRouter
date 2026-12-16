- The detour pass and the final crossing repair route their nets again
  with one function, `routing/reroute.py::rip_up_and_reroute`, where each
  had its own copy of the steps; invariant 4 counts two modules that call
  the kernel's batch (the first routing and this function) and holds that
  no other module rips up a net. The function fixes a defect both copies
  had: a rerouted net that ends at a target fan-out anchor was recorded
  without the anchor's stub, so its line ended at the anchor (12 um in
  front of the port on `multiportmmi_8x8`) and the verification, which
  compared the record with that anchor, reported nothing. No pinned run
  reroutes such a net (the detour pass is off by default, no paper cell
  takes the crossing repair), and no routed result moves. Not changed,
  and now written down: a rerouted net that has a crossing is not
  corrected at its endpoints, and such a run ends as not in order
  (`ARCHITECTURE.md` 2.10).
