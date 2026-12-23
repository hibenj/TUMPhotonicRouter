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
