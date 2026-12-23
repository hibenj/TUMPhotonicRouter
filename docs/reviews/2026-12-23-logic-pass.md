# The pass over the logic of the router (issue 239, part 1)

Begun 2026-12-23 on `main` at `d99fbb29`. No code of the router is
changed by this document. It is written step by step; a step that is not
here yet has not been read.

For each step: what it is for, what it assumes, where it can fail and
how, whether it exists to mend an earlier step, what the literature does
at that place, and a judgement (keep, simplify, rebuild, remove). Every
statement carries its evidence: **run** (a command was run for this
pass, given with the statement), **code** (the lines were read), or
**claimed** (a comment or document says so and this pass did not test
it). What part 2 of the issue has to measure is listed per step.

## 1. The net order

`python/photonic_router/records/route_order.py` (228 lines),
called from `routing/handoff.py::_topological_net_route_order`.

### What it is for

The nets are routed one after another. A net routed earlier is an
obstacle or a crossing partner for every later one, so the order decides
who gets the short path, who pays the crossings and who finds its port
walled in. The order is the one input of the sequential search that is
free.

### What the code does (code)

Eight rules. Seven sort by the depth of the net's source instance first
(hops from an instance without an incoming net) and differ in the second
key: declaration order, declaration order reversed, length of the
fan-out stub, grid span, or planned crossings ascending, descending or
"hybrid". The eighth, `span`, has no depth key. The last key is always
the declaration order of the circuit file.

Three defaults, one per configuration (`default_net_order`):
`topological` (depth, declaration) for discover, `plan-crossings-hybrid`
for guided, `topological-span` for tiles.

### What it assumes

1. **That depth is a place.** Depth is a property of the netlist, not of
   the layout. It orders nets usefully only where the placement puts
   depth `d` in column `d`, so that nets of one depth share a channel
   and nets of different depths do not meet. That is the layered
   placement of the five benchmark families. In a placement that is not
   layered the first key has no geometric meaning. The module records
   the case itself: `span` was added on 2026-10-06 after a mesh in which
   a net of depth 0 routed first ran through the interior of a component
   whose feeds had depth 1 (comment at `route_order.py:61-65`, claimed).
   The remedy was an eighth rule for that circuit, not a change of the
   default.

2. **That the netlist has no cycle.** `depth_by_node_from_jobs` says a
   cycle is "impossible for a real photonic netlist's signal flow" and
   that a member of one "is treated as depth 0". Both are wrong. A ring
   resonator or any feedback loop is a cycle, and the function does not
   give depth 0 (run):

   ```text
   in->a, a->b, b->a, b->out   {'in': 0, 'a': 2, 'b': 1, 'out': 2}
   a->b, b->a                  {'a': 2, 'b': 1}
   z->b, b->z                  {'b': 2, 'z': 1}
   ```

   The node visited first is set to 0 while its cycle is walked and
   overwritten afterwards, and the walk starts from the instance names
   in sorted order. So in a circuit with a cycle the depth of an
   instance, and with it the net order and the routed result, depends on
   how the instances are named. Renaming an instance can change the
   layout. This is a defect, small in code, and independent of stage C.

3. **That the declaration order means something.** It is the last key of
   every rule and the only second key of the default of discover. The
   docstring of `default_net_order` says why discover keeps it: "which
   Benes crossing discovery in discover mode depends on (widest span
   first)" (claimed). So the default is right because the generator of
   the Benes benchmarks happens to list the widest nets first. A circuit
   with the same nets listed in another order is another input to the
   router. Nothing in the documents for a user says that the order of
   the nets in the file is a setting.

### Where it fails, and how

- A wrong order does not fail in this step. It fails later and
  elsewhere: as a net without a route, as more crossings, or as work for
  the repair steps. No message leads back to the order.
- `plan-crossings-*` reads a net that the plan does not know as zero
  planned crossings (`.get(net_id, 0)`, `route_order.py:180`), while
  `span` and `topological-span` raise for a net without a span
  (`spans[...]`, lines 221 and 224). One of the two is the rule; the
  other is a silent second way (code).
- A run that starts unguided and switches to the guided search keeps the
  order of the unguided case (finding B4-02 of the review of
  2026-12-02, still open; claimed).

### The numbers

`HYBRID_DESC_MAX_LAYER_NETS = 16`. The comment gives its measurement
(2026-09-04): most-planned-crossings-first wins on every layer of up to
16 nets and stalls the 32-net middle stage of `benes_32x32`, "where the
widest-span nets committed first form a dense pack of steep diagonals
the shorter nets cannot cross" (claimed). Two things follow from that
sentence alone:

- The data has layers of 16 and of 32 nets and nothing between. Any
  value from 16 to 31 gives the same results on the benchmarks. 16 is
  the lower end of an interval, not a measured optimum.
- The number stands for a cause it does not name. What stalls is not
  "more than 16 nets" but a wall of committed diagonals. The size of a
  layer is a proxy that holds for Benes. A layer of 20 short nets and a
  layer of 12 nets that span the chip are on the wrong sides of it.

### Does it mend an earlier step, or need mending by a later one

It mends nothing. It is mended by everything after it: the rip-up and
reroute, the braid repair and the final crossing repair exist because a
net routed early took what a later net needed. Six of the eight rules
were each added for one circuit or family and are the default of none
or of one configuration (`topological-reverse` and `topological-stub`
for `multiportmmi_128x128`, `span` for one mesh, `topological-span` for
Benes with tiles, the `plan-crossings` rules for the guided ladder). A
set of rules that grows by one per hard circuit is the sign that no
order is right in general, which is what the literature says.

### What the literature does at this place

- Sequential maze routing with a fixed order is the oldest scheme, and
  its order dependence is its known weakness. The classical rules
  (shortest first, most constrained first, fewest pins in the bounding
  box first) are heuristics of the same kind as the eight here, and none
  is right in general.
- Negotiated congestion (PathFinder, and its descendants in FPGA and
  detailed routing) removes the order as an input: every net is routed
  with the others present as cost, not as walls, and the cost of a
  contested resource grows until the nets separate. Design note 0006,
  2.3 already records that the loop here is an ordered rip-up and
  reroute and not that negotiation (inferred there).
- For planar and near-planar problems (the tile configuration, where
  stubs must nest) the order follows from the topology: nets are nested
  by their ends along the boundary, and the nesting is computed, not
  searched. `topological-span` is the heuristic form of that.

### Judgement

**Keep for the 0.x line; rebuild in stage C; one defect to fix now.**

- The eight rules are not a design but a record of cases. Stage C should
  ask the question one level up: whether the order remains an input at
  all (a negotiated loop), or is derived (nesting for tiles, the
  crossing plan for guided). Until then the defaults stay: they hold the
  pinned results.
- Fix independently of stage C: the depth of a cycle (assumption 2), by
  a rule that does not depend on names, and the comment with it.
- State for users that the order of the nets in the circuit file enters
  the result of discover (assumption 3), or remove that dependence.
- Decide the unknown-net case of the plan rules (raise, as the span
  rules do).

### For part 2 to measure

1. Each default under shuffled declaration order, per configuration, on
   the paper cells and the generated circuits: share of runs that route,
   spread of crossings and length. This tests assumption 3 and gives the
   order dependence a number.
2. `HYBRID_DESC_MAX_LAYER_NETS` at 8, 16, 24, 31, 32 and without limit:
   expected identical from 16 to 31 on the benchmarks; the generated
   circuits have layers of other sizes and can separate the values.
3. Each of the six special rules on the circuit it was made for, with
   and without it, on today's router: whether the case that made the
   rule still needs it.
4. `span` (no depth key) as the default of discover on every benchmark:
   whether the depth key earns its place on the layered families.
5. A circuit with a ring under two namings of its instances: whether the
   layout differs.

## 2. The search for one net

`crates/router-core/src/search/` (the kernel `astar/kernel.rs`, the moves
`astar/expansion.rs` and `primitives.rs`, the cost `astar/cost.rs`, the
estimate `astar/heuristic.rs`, the window `astar/window.rs`, the simple
route `astar/simple_route.rs`). The crossings inside the search are step
5 and are left out here. Read for this step: the non-test code of
`primitives.rs`, `cost.rs` (`step_cost`), `heuristic.rs`, `window.rs`,
the loop and the expansion of `kernel.rs`, `move_is_legal` and
`push_or_improve_dense` of `expansion.rs`, the head and the dispatch of
`simple_route.rs`. Not read: `dense.rs`, `diagnostics.rs`, the candidate
shapes of the simple route.

### What it is for

One net at a time gets the cheapest route from its source port to its
target port on a grid on which the routes committed before it are walls.

### What the code does (code)

- **The states.** A cell of the grid and one of eight headings
  (`State { x, y, angle }`), on a uniform grid (2 um in a run).
- **The moves.** Four or six per state: a short straight, a long
  straight, a 90-degree bend to each side and, where they are allowed, a
  45-degree bend to each side. A bend is an L of two legs of the bend
  radius in cells; all its cells must be free.
- **The cost.** Length in um, plus the bend weight per 45 degrees, plus
  the history and the two congestion terms, plus the price of a crossing
  (`docs/COST_WEIGHTS.md` section 1 has the terms and their numbers).
- **The estimate.** With 45-degree turns the octile distance, without
  them the Euclidean one; plus the cheapest bend once, where the heading
  does not point at the target; and the best last move into the target.
- **The window.** The box around the two ports, widened by 5 % of the
  distance or 12 cells. One window, no second try
  (`routing_window_max_expansions` 0, the fall-back to the whole grid
  off, both since 2026-11-05).
- **The limits.** 5,000,000 expansions per attempt, an optional time
  limit, an optional budget per net.
- **Before the search: the simple route.** A straight line, an L, a Z
  and a turnaround are tried cell by cell; the first that is legal is
  the route and the kernel does not run.

This is a state-lattice search: the form robotics uses for a vehicle
with a turning radius, and the form LiDAR uses for curved waveguides
(from memory; not looked up for this pass). As a choice of method it is
the expected one for this problem.

### What it assumes

1. **That the cost is what a designer wants less of.** It is a length
   with penalties in the same unit. The penalties have no physical
   origin: 12 um per 45 degrees and 200 um per crossing nobody planned
   are numbers that reproduce results (`docs/COST_WEIGHTS.md`: "no
   derivation recorded" for the 12, a sweep that is not kept for the
   200). The quantity photonic routers minimise in the literature is the
   insertion loss: dB per length, per bend and per crossing, all three
   from the PDK. With loss as the unit the two numbers would be
   read from the technology, not tuned, and a user who changes the
   bend radius or the crossing component would get weights that follow.

2. **That an L of two legs stands for a bend.** In length it does not: a
   90-degree bend of radius r is booked as 2 r and realised as an arc of
   1.57 r, so every 90-degree bend costs 0.43 r more than it is long
   (2.6 um with the legs of 6 um that a 5 um radius gets on a 2 um
   grid); a 45-degree bend is booked almost exactly (code, arithmetic).
   The error leans the same way as the bend weight and is small beside
   it. It matters where length is the result: the length a run reports
   must come from the realised geometry, not from the search.

3. **That the first window holds the route.** Measured on the 27 paper
   cells ("every route came from the first window",
   `docs/COST_WEIGHTS.md`, claimed). Those are layered placements with
   free channels. A net that has to go around a large component needs
   more than 5 % or 12 cells of margin. The failure then says
   `WindowExhausted`, so it can be told from "no route"; what the run
   does with it is the business of the next step (rip-up), and ripping
   other nets does not help a net whose way lies outside its window.

4. **That the search is quick where the route is plain.** It is not
   (run, see "The simple route" below).

### Where it fails, and how

- No route inside the window, the cap of expansions reached, the time
  limit reached, the request rejected at the entry: five named causes
  (`SearchFailure`), each reported. This is in order.
- A request that the entry guards reject (`rejected_outcome`: a negative
  tolerance, an empty mask of target angles, a port outside the map)
  ends as a failed search with zero counters, not as an error of the
  input. A port outside the map is a wrong input and reads like a net
  without a route (code).

### The simple route (run)

`benes_8x8` and `benes_16x16`, the benchmark's own settings, with and
without `--set router.negotiation.disable_simple_route_probe=true`, one
run each on `d99fbb29`:

| | simple routes | failed attempts | expanded states | crossings | total |
| --- | --- | --- | --- | --- | --- |
| `benes_8x8`, with | 35 of 48 | 4 | 5.8 million | 16 | 13.0 s |
| `benes_8x8`, without | 0 | 0 | 13.2 million | 16 | 30.5 s |
| `benes_16x16`, with | 83 of 128 | 8 | 33.0 million | 88 | 79.8 s |
| `benes_16x16`, without | 0 | 0 | 53.9 million | 88 | 126.3 s |

All four runs end `ok=yes`. Three things follow.

- **The kernel needs about 200,000 expansions for a net that a straight
  line, an L or a Z connects** (7.4 million more for 35 nets, 20.9
  million more for 83; the two runs do not route identical nets, so the
  figure is an estimate). A route of at most two bends in free space
  should cost a search some hundreds of expansions. The simple route
  exists to mend this, and it mends 65 to 73 % of the nets of these two
  circuits.
- **Why the kernel is slow there is a hypothesis, not a finding.** The
  estimate knows one bend at most. A Z needs two, a route between ports
  that face each other with an offset needs two, a turnaround four. For
  each missing bend the estimate is 12 or 24 um too low, and a search
  must expand every state whose cost so far plus estimate lies below the
  true cost: a band of that width around every way to the target, in
  eight headings. The proactive congestion term (4 um per blocked cell
  beside a straight step, in 13 benchmark files) widens the gap further
  wherever a route runs beside anything.
- **The simple route is not the route the kernel would find.** It takes
  the first legal shape in a fixed order, by its own rule of what is
  legal ("the two rule sets are not unified", the module says so). With
  it, 4 and 8 attempts fail and are routed again; without it, none
  fails. So the mend of the search makes work for the mend of the order.

### The numbers

`docs/COST_WEIGHTS.md` lists them. What this pass adds:

- The tie-breaker prefers the entry with the larger cost so far with
  45-degree turns and the smaller without. The first is the usual choice
  (go deeper along a tie). The second makes a search walk a tie in
  breadth; no reason is recorded, and it is the setting of the 13
  benchmark files that switch the 45-degree turns off.
- Without 45-degree turns the estimate is the Euclidean distance. With
  only 90-degree bends from an axis heading every route is a staircase
  and the tight estimate is the Manhattan distance; the Euclidean one is
  up to 29 % lower, which costs expansions and gains nothing.
- `diagonal_correction_needed` in `heuristic.rs` is true only where
  `direction_reaches_target_ray` is false, and that alone already adds
  the bend. The term changes nothing (code).

### Does it mend an earlier step, or need mending by a later one

It mends nothing. It is mended twice: by the simple route in front of it
(speed) and by everything after it (a route that is cheapest for one net
and wrong for the circuit).

### What the literature does at this place

From memory, not looked up for this pass:

- A lattice search over position and heading takes its estimate from a
  table: the exact cost between two poses in free space, computed once
  per set of moves by a search without obstacles and looked up by the
  offset and the two headings (the "non-holonomic without obstacles"
  heuristic of Hybrid A*, the heuristic look-up tables of lattice
  planners). Such a table knows that a Z has two bends.
- The cost of a photonic route is its insertion loss, with the terms
  from the technology (the optical routers before LiDAR, and LiDAR).

### Judgement

**Keep the method; rebuild the estimate; then ask whether the simple
route is still needed; move the cost to loss in stage C.**

- The lattice search is the right tool and the kernel is one body with
  one interface. Nothing here argues for another method for one net.
- The estimate is the weakest part and the cheapest to replace: a table
  of free-space costs per pair of headings, built from the same moves
  and the same bend weight, admissible by construction. The second
  engine (`grid_dijkstra.rs`) is the oracle that proves a new estimate
  changes no cost.
- With a tight estimate the simple route loses its reason. It is 3,400
  lines with its own legality rule and it changes results. If the
  kernel then routes the plain nets in comparable time, remove it.
- The unit of the cost (loss, not a length with tuned penalties) is a
  question for stage C, with the user parameters of issue 241: it
  moves every pinned result.
- Small and independent: a port outside the map is an error of the
  input, not a failed search; the redundant term goes.

### For part 2 to measure

1. The expansions of the kernel on single nets in free space, by shape
   (straight, L, Z, offset, turnaround) and distance, against the
   expansions an exact free-space table gives: this tests the hypothesis
   on the estimate before anything is built.
2. The table above on the nine paper cells and on ADEPT, with the total
   length added, three runs each: what the simple route saves and what
   it changes.
3. The share of failed searches per cause (`WindowExhausted` against
   the others) on the generated circuits and the private ones, and how
   many of the first kind a second window would have routed.
4. The two tie-breakers and the two estimates exchanged on the 13
   benchmark files without 45-degree turns: expansions and results.
5. The length a run reports against the length of the realised
   centre-lines, per net: whether the 0.43 r per bend reaches a report.

## 3. Rip-up and reroute

`crates/router-core/src/engine/negotiation/` (`loop_.rs`, `budget.rs`,
`ripup.rs`, `queue.rs`, `probe.rs`, `attempt.rs`, `crossing_free.rs`).
Read for this step: the non-test code of `loop_.rs`, `budget.rs` and
`ripup.rs`, `probe_net_for_repair` of `probe.rs`, and
`search_and_commit` and `commit_simple_probe` of
`engine/search_calls.rs`. The braid passes that follow every commit are
step 4.

### What it is for

A net that finds no route while the nets before it are walls gets a
route after all, by taking some of those nets away and routing them
again.

### What the code does (code)

The nets are routed in the order of step 1, in rounds.

- **One net's turn.** The search. If it fails and the net has not failed
  before, the same search once more. If it still fails: the probe, a
  search of the same net as if no other net were there, which names the
  committed nets its route meets. The nets that route would cross
  illegally are ripped (each at most once per epoch; if there is none,
  the first blocker that has not been ripped yet). Then the search a
  third time. The ripped nets go to the front of the queue, a net that
  is still without a route to the back.
- **The end of a round.** For every net that failed, the blockers its
  probe named are ripped, their cells get history, and both go to the
  front of the next round.
- **History.** Every committed route adds 1 to its cells. Only a net
  that has failed or was ripped pays for it (weight 2).
- **The resets.** The history is cleared once, at the second rip-up at a
  round's end, and after two rounds in which no net was committed.
- **The budgets.** 2, 10 and 30 million expansions for a fresh net's
  first try, its second and a net that has failed; none in the last
  round.
- **The end.** All nets routed, or the rounds used up: then the batch is
  returned with what routed and the name of one net that did not.

The module calls this "negotiated" and "in LiDAR's style", and its rules
carry the names of LiDAR's functions (claimed).

### What it assumes

1. **That the route a net would take alone names what is in its way.**
   Ripping everything on that route makes room for this net by
   construction. It is not the smallest set, and it is found only after
   the net's own search has run to its end: a net that cannot be routed
   pays a whole search (up to its budget) to learn that, and then a
   second search (the probe) to learn why.

2. **That a net which was moved once need not be moved again.** "Once
   per epoch" is what ends the loop where two nets want the same
   channel. It is a stop, not an argument that the loop comes to rest:
   the two resets take it back, by counts (the second rip-up, two rounds
   without a commit) that are LiDAR's and the paper runs' (claimed) and
   have no derivation here.

3. **That history says where the contest is.** Every commit adds
   history, contested or not. So history marks where routes have been,
   and a ripped net is pushed away from everything that was ever
   routed, its own old route included. In the negotiation of the
   literature history grows only on what two nets claimed at the same
   time. Design note 0006, 2.3 already says that this loop is an ordered
   rip-up and not that negotiation; the name of the module says the
   opposite.

4. **That the same search, run again, can end differently.** It can, and
   that is the finding of this step (run):

   ```text
   benes_8x8, --set router.diagnostics.native_repair_diag=true
   net=19 kind=plain        expanded=0       outcome=failed
          error="Illegal realized crossing: net 19 intersects net 18
                 at (1892.507, 442.144) (not_perpendicular)"
   net=19 kind=plain_retry  expanded=510212  outcome=routed
   ```

   The same for nets 23, 27 and 31; these four are all the failed
   attempts of the run, and no net is ripped in it. The first try is a
   simple route (no expansion) that the cells allowed and the realised
   geometry refused: it meets a neighbour at an angle. The second try is
   the same call and reaches the kernel. So the retry does not repeat
   the search; it runs the search that the simple route had kept from
   running. What makes the second call skip the simple route was not
   traced in this pass. `budget.rs` says it in passing ("the retry,
   which may see state the failure changed"); the rule "a fresh net gets
   two tries" stands on a side effect of a failed commit.

### Where it fails, and how

- The rounds run out: the run names one net and the number still
  unrouted, and returns the rest. In order.
- The probe finds no route for a net alone: the batch ends at once
  (`ProbeAborted`). Right: no rip-up can help such a net.
- A net fails by `WindowExhausted` (step 2): the probe runs in the same
  window, finds a route through the other nets and rips them, although
  the net may have had a free way outside the window. Not tested; a
  question for part 2.

### The numbers

Seven, none in `docs/COST_WEIGHTS.md` except the two of the history:
the three budgets (2, 10, 30 million), the two reset counts (2 and 2),
the history weight 2 and increment 1. The budgets bound time and are
not sized to a circuit; since 2026-11-09 the first is only the threshold
of the retry rule (code). The plain nets of step 2 need about 200,000
expansions and the hardest net of `benes_16x16` 2.7 million (run), so on
these circuits no budget binds.

### Does it mend an earlier step, or need mending by a later one

It mends the order (step 1): it exists because nets are walls for each
other and one order is fixed. Its retry rule mends the simple route
(step 2). On `benes_8x8` and `benes_16x16` in discover it rips nothing
(`repairs=0`, run): where the search may cross at a price, a net is
rarely without a route, and the loop is one pass over the order. How
much it works on the larger cells and in the guided configuration is
for part 2 to count.

### What the literature does at this place

From memory, not looked up for this pass:

- Rip-up and reroute in an order, with a rule against cycles, is the
  classical repair of sequential routing. It is what this loop is.
- Negotiated congestion (PathFinder) has no failed search and no probe:
  nets may share for a price that rises with each iteration and with
  the history of the contested resource only, until no resource is
  shared. Every net is routed again in every iteration, which makes the
  result independent of the order.
- LiDAR is the model named in the code. Whether its loop is what stands
  here was not compared in this pass; issue 201 has the reference code.

### Judgement

**Keep for the 0.x line; simplify one rule now; the choice between this
loop and a true negotiation is the centre of stage C.**

- The loop does what it says and ends in a named way. On the two
  circuits measured it hardly runs. That is not a reason to rebuild it
  now.
- The retry rule should say what it does: a route that the realised
  geometry refuses falls through to the kernel in the same call (the
  halo-only conflict already does that in `search_and_commit`). Then
  the second try of a fresh net and the first of the three budgets can
  go. The routes should not move; the pin gate says whether they do.
- The stage C question is the one of step 1 from the other side. If
  nets may share at a rising price, the order, the probe, the "once per
  epoch" rule, the resets and the budgets fall away together, and the
  crossings of step 5 become the case "sharing that is allowed at a
  fixed price". If they may not, this loop stays and the order has to
  be made good. The two cannot be judged apart.
- The name: either the module is renamed or the document says in its
  first line that "negotiated" here means an ordered rip-up.

### For part 2 to measure

1. Per paper cell, per configuration, and on ADEPT: rounds, local and
   round-end rip-ups, resets, failed attempts by cause. This says where
   the loop works at all.
2. The four nets above with the simple route refused in the same call:
   whether routes and pins stay.
3. Each reset switched off, and "once per epoch" lifted to twice: which
   cells change, which no longer end.
4. History on contested cells only against history on every commit, on
   the cells where the loop rips at all.
5. A net that fails by its window: how often, and whether the nets
   ripped for it were in its way.

## 4. The braid repair

`crates/router-core/src/engine/negotiation/braid.rs` (490 lines without
tests), called after every commit of the loop of step 3
(`braid_passes_after_commit`). Read: `try_braid_repair`,
`run_braid_repair_passes`, `most_braided_partner`,
`try_ripup_single_victim_and_reroute_with`.

### What it is for

Two nets that cross each other twice or more (a braid) are made to cross
less often.

### What the code does (code)

After a net is committed: find the committed partner it crosses most
often, twice at least. Copy the whole committed state (the obstacle map
included). Rip both, route this net first and the partner second, each
under a budget of 10 million expansions. Keep the result if both routed
and the crossings between the two went down; otherwise put the copy
back and remember the pair as failed for this round. At most four
passes per commit.

### What it assumes

1. **That a braid comes from the order of the two nets.** The partner
   was routed first and its route lies across the way of this net, so
   that crossing it twice was cheaper than going around. Routing the two
   in the other order is the remedy. This is the local form of the
   question of step 1; the module says so itself ("fix the order
   locally").

2. **That fewer crossings between the two is better for the circuit.**
   The test for keeping looks at this pair only. The two new routes may
   cross third nets more often or be longer than before; neither is
   compared (code). So a kept repair can raise the number of crossings
   of the run.

3. **That the search may make a braid in the first place.** A crossing
   costs 200 um whatever the partner, so a second crossing of the same
   partner is as cheap as the first. The state of the search has room to
   know which partners a route has crossed (`crossed_mask`), used today
   only by an option that is off (code).

### Where it fails, and how

It cannot fail the run: whatever does not improve is put back. Its cost
is time: a copy of the obstacle map and up to two searches per pass,
whether or not the result is kept.

### The numbers

Three: 2 (crossings that make a braid), 4 (passes per commit,
`NEGOTIATED_BRAID_MAX_PASSES`), 10 million (expansions per search,
`NEGOTIATED_BUDGET_BRAID`). None is in `docs/COST_WEIGHTS.md`. The 2 is
not a choice: twice is the least that can be undone. The other two have
no derivation recorded.

### Does it mend an earlier step, or need mending by a later one

It mends the order (step 1) and the price of a crossing in the search
(step 5), after the fact. On `benes_8x8` in discover it never starts
(run: no `native_repair_braid_start` in the trace of step 3). The
comments name the circuits it was made for: `multiportmmi_64x64` and
`benes_32x32` with the guided router (claimed).

### What the literature does at this place

From memory, not looked up for this pass: in a drawing with the fewest
crossings no two curves cross twice. Two curves that cross twice
enclose a lens, and exchanging their two arcs between the crossing
points removes both crossings without moving anything else: each curve
takes the place the other had, and every third curve crosses the pair
as often as before. No search is needed, and no other net can get
worse.

### Judgement

**Keep for the 0.x line; simplify in stage C to an exchange of arcs, or
remove with the order.**

- The step is safe (it restores what it does not improve) and bounded.
- Its test is too narrow: at the least it should not keep a result that
  raises the crossings of the run. That is a small change and can move
  a pinned result, so it needs the numbers first.
- The better form is the exchange of arcs: it needs no search and no
  copy of the map, and it cannot harm a third net. It needs room for two
  routes side by side where the crossings were; whether the grid gives
  that room is what has to be tried.
- If stage C replaces the order by a negotiation, braids should not
  arise from the order any more, and the price of a second crossing of
  the same partner can be set in the search.

### For part 2 to measure

1. Per paper cell and on ADEPT: braid passes started, kept, put back;
   the time they take; for each kept one, the crossings and the length
   of the run before and after, not only of the pair.
2. With `disable_braid_repair`: crossings, length and time of each cell.
3. How many braids of today's results could be undone by exchanging
   arcs, counted on the routed geometry without building anything.

## 5. The crossing plan and the crossings in the search

The plan: `python/photonic_router/crossings/` (5,900 lines) and
`routing/crossing_plan_stage.py`. The crossings in the search:
`crates/router-core/src/search/astar/crossing_rules.rs` (2,400 lines),
`engine/crossing_reservation.rs` (3,100), `engine/crossing_geometry.rs`
(1,300), `crossings.rs`.

Read for this step: `docs/ARCHITECTURE.md` 2.3, 2.7, 2.9 and 2.11; the
types of `crossings.rs` and of `crossing_rules.rs` (the partner, the
configuration, the key of a state); the verdicts of
`crossing_geometry.rs`; `search_and_commit` of step 3. **Not read: the
bodies of the three large files.** What is said below about how a
crossing is judged in the search is from their types and from the
architecture document, and is marked claimed. This step is the thinnest
of the pass so far and the one with the most code behind it; the
reading of the three files is owed before part 2 measures here.

### What it is for

Where two nets must cross, they cross in a way the crossing component
allows: at a right angle, with a straight piece before and after on
both nets, away from the next crossing and from a port. And they cross
as seldom as the circuit allows.

### What the code does

Three ways, one per configuration (claimed, `docs/ARCHITECTURE.md` 2.3
and 2.7):

- **discover.** No plan. A search may go through a committed net where
  the rule allows a crossing, for 200 um of cost.
- **guided.** A plan first: the chip is cut into bands between columns
  of components; a net whose two ends face each other across one band
  is confined to it; two confined nets must cross exactly when their
  order differs between the two walls. The planned pairs cross for 0,
  every other pair for 200, a net without a planned crossing may cross
  nobody until the last round, and the plan sets the net order (step
  1).
- **tiles.** The same plan, built before the routing: per band a
  structure of crossing components is placed, the nets are cut into
  stubs between ports and tiles, and the stubs are routed without any
  crossing.

In the search a crossing is a move the kernel sends to a second tier
(step 2): the state gets an extension (the partners crossed, the
straight run so far, the straight run still owed after a crossing), and
the states with an extension are kept in a hash table, not in the dense
arrays (code: `CrossingExtension`, `Frontier`).

After a route is committed its crossings are judged again on the
realised geometry, with the verdicts `not_perpendicular`,
`margin_short_*`, `too_close_*`, `footprint_blocked`, `missing_event`
(code: `CrossingVerdict::reason`). After all nets are routed they are
judged a third time (step 8).

### What it assumes

1. **That the band model is the circuit.** For nets confined to a band
   the count is exact: the fewest crossings of curves between two walls
   is the number of pairs whose order differs. A design outside the
   model is refused and routed as in discover (claimed). That is a
   clean edge. On the circuits that are not the paper's, 10 to 35 % of
   the nets pass a column (claimed, 2.3), so guided and tiles are ways
   for Benes and ADEPT, as the owner said on 2026-11-22.

2. **That 200 um is what a crossing is worth.** The number came from a
   sweep on one circuit that is not kept (`docs/COST_WEIGHTS.md`). In
   loss a crossing is worth much more waveguide than that (a tenth of a
   dB against one or two dB per centimetre: several hundred to more
   than a thousand um; from memory, to be set from the PDK). In
   discover the price is the only thing that keeps the number of
   crossings down, so the result depends on it directly. It is the unit
   question of step 2.

3. **That the search's judgement of a crossing is the realised one.** It
   is a model of it on the grid. Step 3 shows the two apart on
   `benes_8x8`: four routes that the cells allowed met a neighbour at an
   angle once realised (run). Each difference is a search that has to be
   made twice, and step 8 exists for the ones that are found last.

4. **That a route must carry its straight run in its state.** A crossing
   needs a straight piece before it, so the search remembers how long it
   has gone straight. That multiplies the states by the margin and moves
   nearly every state of a discover search out of the dense arrays
   (claimed, the comment at `Frontier::extended_state`, with its own
   measurement of 10 % and 5 % of the run time).

### Where it fails, and how

- A crossing the search made and the realised check refuses: the commit
  fails with the reason and the place (`Illegal realized crossing: net
  19 intersects net 18 at (...) (not_perpendicular)`, run). In order as
  a message; the cost is the second search.
- In discover, after a net's plain search failed and the crossing
  search found nothing legal, the call ends with `No legal LiDAR
  crossing route found` and the net goes to the rip-up (code,
  `search_and_commit`).
- A design outside the band model under guided or tiles: one warning,
  routed as discover (claimed).

### The numbers

The two prices (200 and 0) are in `docs/COST_WEIGHTS.md`. The half size
of a crossing and the run-out of a bend come from the component and the
bend radius, as they should. Not collected in this pass: the constants
inside the three files that were not read.

### Does it mend an earlier step, or need mending by a later one

The plan mends nothing: it is the one place where the router derives
something from the circuit before it searches. The crossings in the
search are mended by the retry of step 3, the braid repair of step 4
and the final repair of step 8.

### What the literature does at this place

From memory, not looked up for this pass: routing in two parts, first
the topology (which nets cross, in which order along each net), then the
geometry, is the usual answer where crossings are costly: planarise,
then embed. The plan here is that first part for one family of
placements. Discover is the other school: decide the topology while
searching, at a price.

### Judgement

**The plan: keep, and widen in stage C. The crossings in the search:
simplify. The three ways: fewer.**

- The plan is the soundest part of the router: exact where it applies,
  and it says where it does not. Stage C should ask how far it can be
  widened (the passage paths of 2.3 are a start that reports and plans
  nothing yet), because a plan removes the order (step 1) and the price
  (assumption 2) from the result together.
- Three ways to make a crossing are two too many to keep equally good.
  The owner's yardstick is Benes and ADEPT, where the plan applies. So
  the question for stage C is whether discover remains a way of its
  own or becomes what guided does with an empty plan.
- An idea to test, not a finding: a crossing as one move ("go straight
  through the partner, with the margin before and after") would need no
  straight run in the state, because the move brings its own. The
  states would be cell and heading again, in the dense arrays, in every
  configuration.
- One judgement of a crossing, not three: the rule the realised check
  applies should be the rule the search applies, so that a commit
  cannot refuse what the search allowed. `docs/ARCHITECTURE.md` section
  10, invariant 7 says this is meant; the run of step 3 says it does
  not hold for the simple route.

### For part 2 to measure

1. Per paper cell and on ADEPT, per configuration: crossings against the
   number the plan gives (the lower bound for confined nets), and the
   commits the realised check refused, by reason.
2. The price of a crossing at 100, 200, 400, 800 and 1,600 um in
   discover: crossings and length. This shows how much of the result
   the one number holds.
3. The share of states with an extension, and the run time, in discover
   against guided on the same cell.
4. Before measuring here: read the three files, and add to this step
   what the reading changes.
