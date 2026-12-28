# 0012: A file for a circuit placed by hand

Status: **agreed by the repository owner on 2026-12-24: the placement
file (alternative B) now, the GDS form (alternative A) when instances and
nets are added** (section 7, answer 1; decision
[0026](../adr/0026-a-circuit-placed-by-hand-is-saved-as-a-placement-file.md)).
Nothing is built yet. Proposed on 2026-12-23 from issue 42, whose
smallest cut (the local page, slices 1 to 6) is in `main`.

## 1. Context

The page (`python/photonic_router/ui/`) loads a circuit, draws it by
itself and routes it. Issue 42 names the next step: placing by hand
(move an instance, add one from the PDK, draw a net between two ports)
and saving "the circuit as a file the reader reads".

The reader (`circuits/reader.py`, design note 0008) reads two forms:

1. a Python file with `build_schematic()` and three tables of the
   path-length analysis as module attributes (`benchmark_metadata.py`);
2. a GDS with a SPICE netlist `<name>.cir` beside it (note 0009,
   `circuits/gds_source.py`), whose tables are derived from the file and
   from `[kinds]` and `[instances]` of its `.toml` (`derived_tables.py`).

Either has a `.toml` beside it with `[flags]` and `[config]`.

What `main` does today with a moved instance: nothing takes one. A place
is changed by editing the Python file or by writing the GDS anew.

## 2. Goals and non-goals

- A user moves instances on the page, saves, loads the saved file again
  and routes it, on the page and on the command line alike
  (`PURPOSE.md` section 4: one circuit, one run, whichever entry).
- What is saved is the circuit that was loaded with the places changed
  and nothing else changed: the same nets in the same order, the same
  tables, the same settings. A run of the saved file with no instance
  moved gives the layout the loaded circuit gives.
- The loaded file is never written over.
- Non-goals of this note: adding or removing an instance, drawing or
  removing a net, rotating and mirroring by hand, placement by the
  router (issue 246). Section 6 says what each alternative means for
  them.

## 3. What was measured: saving as a GDS with a netlist (alternative A)

Three Python circuits were written out as form 2 (the unrouted layout
as `<name>.gds`, the nets as `<name>.cir`, the `.toml` copied), read
back and routed in both forms with the same flags, with and without
path-length matching. No circuit under `benchmarks/private/` was used;
there is no ADEPT circuit outside it, so `cascade_12_compact` stands in.
The scripts are not in the repository; the numbers are of one run each.

| | `benes_4x4_flat` | `benes_8x8_flat` | `cascade_12_compact` |
| --- | --- | --- | --- |
| read back: errors, warnings, missing for matching | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| instances, nets | 32, 40 | 96, 128 | 99, 129 |
| places that differ; XOR of the unrouted layouts | 0; empty | 0; empty | 0; empty |
| nets equal as pairs of ports; first port equal | 40 of 40 | 128 of 128 | 129 of 129 |
| nets at the same place in the order | 0 of 40 | 0 of 128 | 4 of 129 |
| internal delays, resolved: equal of declared | 20 of 32 | 56 of 96 | 99 of 99 |
| routed, no matching: XOR of layer 1/0 | 0 | 0 | 2,577.3 um² |
| routed, matching: groups; over tolerance; XOR | 12 = 12; 0; 0 | 40 = 40; 0; 0 | 42 = 42; 0; 2,771.2 um² |

All twelve runs ended `ok=yes`. What does not come back:

1. **The order of the nets.** The reader of a netlist orders the nets by
   their first appearance on the instance lines, and nets of one depth
   are routed in the declared order. On `cascade_12_compact` the routed
   layout differs; a Python variant with the nets in the order the GDS
   reading gives is equal to the GDS form (XOR 0), one with the names
   in capitals only is equal to the Python form. Sorting the instance
   lines does not restore the order (2 of 40, 2 of 128, 6 of 129 nets).
2. **A second save.** A circuit that was itself read from a GDS and is
   written out the same way is refused when read: "the cell
   '..._gds_8bf67f1c_01dd759d' does not say which gdsfactory function
   built it". Seen on `benes_4x4_flat`, repeated once.
3. **The delay `"auto"`.** A Python table may say `"auto"`; a `.toml`
   takes a number. On the Benes circuits the 2x2 couplers resolve to 0
   in the Python form and to 25.5 um by the rule of the kind in the GDS
   form. Nothing asked for a line; two lines (`[kinds.mmi2x2]`,
   `internal_delay_um = 0.0`) make them equal. The routed result did
   not move here.
4. **Names and settings.** Net names come back in capitals (SPICE);
   the component of an instance becomes `<kind>_gds_<key of the file>_
   <key of the cell>`, where the first key changes with every save; the
   settings of the instances (32, 96, 99 carry some) are gone; the other
   tables of a module (`NODE_DEPTHS`, `TOPOLOGY_METADATA` and others)
   are written nowhere.

Kept: the names of the instances and their order, port names, places,
mirroring.

Not measured: a circuit with a rotation other than 0, with cells of a
PDK other than the generic one, with a kind outside the built-in table
or with names that need quotes; per-net lengths; the variant in GDS
order with matching.

## 4. Design recommended: a placement file (alternative B)

The circuit stays the file it is. What the user changed is saved beside
it as places, and a run applies them:

```toml
# benes_4x4_flat_by_hand.toml, written by the page
circuit = "benes_4x4_flat"

[place.sw_s0_0__mmi_in]
x = 120.0
y = -35.0
```

- **What it holds:** the circuit it belongs to, as the command line
  names it, and for each moved instance its place in micrometres. An
  instance it does not name stays where the circuit puts it. Rotation
  and mirroring get their keys when they can be changed by hand.
- **Who reads it:** `find_circuit` takes a third ending. A source that
  ends in `.toml` and holds `circuit` is that circuit with its places
  applied to the schematic after it is built; its flags and settings
  are those of the circuit's own `.toml`. The flow, the checks and the
  page then see a circuit like any other, and its name is the name of
  the file, so its layout does not write over the one of the circuit.
- **Told apart from the defaults of a circuit:** today a `.toml` is read
  only as the file beside a circuit of the same name, never as a source.
  A `.toml` given as the source is a placement file and has to hold
  `circuit`; one without it is refused with that sentence. A file with
  `circuit` that lies beside a circuit of its own name is refused as the
  defaults of that circuit (`_check_the_table_names` knows no such
  key), so the page does not save under the name of a circuit that is
  there. The name of the file is a circuit name as the reader checks
  one: letters, digits and `_`.
- **What is refused, with the file and the line:** a circuit that is
  not found; an instance the circuit does not have; a value that is no
  number; a key that is not known; a placement file that names a
  placement file.
- **Who owns what:** the reader owns the form and the errors; the page
  writes the file through one function of `circuits/` that the tests of
  the reader also read with, so the two cannot drift apart.
- **The same form serves issue 246:** a placement the router computes is
  a set of places for the instances of a circuit.

The loaded circuit, its nets, their order, its tables and its settings
are not written, so none of the four losses of section 3 can occur.

**As built (slice 1, `circuits/placement_file.py`):** `circuit` is a
name under `benchmarks/` or the path of a Python file, and a path that
is not absolute starts at the directory of the placement file. A place
holds both `x` and `y`, the values of the instance's placement in the
schematic. A placement file that names a GDS is refused: the routed
result of a GDS circuit is the user's file with the routes added
(`circuits/gds_result.py`), in which every instance stands where the
file has it, so moving one needs a decision on what is written (place:
issue 42). The line of a refusal is the line of the table or key where
the file spells it plainly; an inline table is named by the file alone.

**As built (slice 2, `ui/placing.py`, `ui/page.html`):** the page moves
an instance by a drag or by the arrow keys in steps of 1 um (the note
said "on the grid of the circuit"; a circuit names no grid of its own,
and the routing grid is a setting of a run). The moves are held by the
page until they are saved; a run routes what is saved, so "Route" is off
while moves are not saved. Undo takes back move after move. The file is
not written beside the circuit: a name is saved in the directory the
server was started in, a path where it says, so a circuit in a directory
that cannot be written is placed like any other. A placement file that
is there is written over at the second press under the same name;
nothing else is ever written over. An instance placed relative to
another (`x` as text) is refused when saving.

**As built (slice 3, `circuits/placement_file.py`):** a place may hold
`rotation` (degrees, counter-clockwise) and `mirror` (true or false)
beside `x` and `y`. They are the entries of the same name of the
instance's placement in the schematic and mean what they mean there, so
the file adds no rule of its own: a circuit read from a placement file
is the circuit whose `build_schematic()` sets those values. A place
that does not say one of them leaves it as the circuit has it (a file
that only moves does not turn an instance back, and every file written
before means what it meant). `x` and `y` stay required. `rotation` is
any finite number, as in a schematic; `mirror` only a truth value: a
mirror at a port or at an x, which a schematic can say, is refused.
Measured before on `main`: a schematic with a turned or mirrored
instance is read, drawn and routed without a refusal or a warning, and
the ports follow.

**As planned and built (slice 4, the page turns and mirrors; `ui/page.html`, `ui/placing.py`, `ui/server.py`):**

- *What the user does.* With "Move components" on and a component
  picked: "Turn" (key R) turns it a quarter turn counter-clockwise,
  Shift+R clockwise, and "Mirror" (key M) mirrors it left to right. The
  middle of its box stays where it is. Each is one move for "Undo
  move". The page offers quarter turns only.
- *Who knows what.* The page keeps to the terms the server sent it: the
  place, angle and mirror of the instance in the layout (mirrored at
  the x axis of the cell, then turned, then moved). It does not know
  the terms of a schematic. A schematic mirrors at the other axis, and
  the installed gdsfactory moves a mirrored reference besides
  (`circuits/gds_source.py` says how, for the reader of a GDS, which
  has the same question in the other direction).
- *What the page sends.* Beside `moves` (instance to `[dx, dy]`, as
  before) a request to save may hold `turns`: instance to
  `[angle, mirror]`, the angle and the mirror the instance has on the
  page now. An instance that was only moved is in `moves` alone, and
  its place is the schematic's plus the move, as before.
- *What the server writes.* For a turned instance: where the loaded
  circuit draws it, plus its move, with the angle and mirror sent, is
  a transformation in the layout; the one rule that turns such a
  transformation into a placement of the schematic (today
  `_placement` of the reader of a GDS, then shared) gives the `x`, `y`,
  `rotation` and `mirror` of its place. There is one such rule in the
  code, and a test reads the saved file back and finds the instance
  drawn where the page had it.
- *What is refused.* A turn of an instance whose placement in the
  schematic is given at a port or by an edge (`port`, `xmin`, ...): its
  `x` and `y` are then not the place of its origin, and the rule above
  does not hold. As built: one given for a point of its box (`port`);
  a circuit with an edge, a shift or a place relative to another
  instance is refused when it is read, before the page shows it
  (issue 283, `records.layout_from_schematic.what_is_not_read`). The page is told at loading which
  instances these are and why (`Placing.not_turned`, the sentence a
  save is refused with), so it says so when the turn is tried and not
  only when it is saved.
- *As built besides.* The rule is `placement_of_transformation` in
  `circuits/gds_source.py`. Measured before it was used here: for a
  `straight`, an `mmi1x2` and a `bend_euler` at rotation 0, 90, 180,
  270 and 45, mirrored and not, it gives back the placement the
  schematic had, exactly for the quarter turns and within 0.2 nm at 45
  degrees (the page is sent places rounded to the nanometre).

## 5. Alternatives considered

- **A, GDS with netlist and `.toml`.** No new form, and the only one of
  the three that can hold a circuit with instances and nets added. As
  measured it is not the loaded circuit with the places changed: the
  order of the nets changes a routed result, a second save is refused,
  `"auto"` has no spelling. Each can be mended (an order of the nets in
  the netlist or the `.toml`; the kind of a cell kept through a save; a
  spelling for `"auto"`), and each is a change of the reader of a GDS
  that users of their own GDS files also meet. Not taken for moving
  instances, where B loses nothing; section 6 says where A returns.
- **C, a Python file written by the page.** Rejected: a generated file
  that is then kept by hand, and a module is code the page would run.
- **D, places in the `.toml` of the circuit itself.** Rejected: saving
  would write into the loaded circuit's own files, and one circuit could
  have one placement only.

## 6. What this leaves open, and where it goes

Adding an instance, removing one and drawing a net change the circuit,
not its places, and a placement file cannot hold them. They need a whole
circuit in a file, for which A is the candidate, with the three mends of
section 5 first (issues 268, the order of the nets; 269, a second save;
270, the delay `"auto"`). That is a note of its own when that slice
starts (place: issue 42). *Added on 2026-12-28:* that note is
[0014](0014-a-circuit-with-instances-and-nets-added-by-hand.md); its
section 1 says where the three mends stand (268 and 269 are built, 270
became a requirement for the writer of a circuit). Choosing B now does
not decide it: the places of B apply to a circuit of either form.

## 7. For the owner to choose

Which file a hand-placed circuit is saved in:

1. **B now, A when instances and nets are added** (recommended): the
   smallest file, nothing lost, one more ending for the reader.
2. **A now, mended first:** one form for everything; three changes of
   the reader of a GDS before the first instance can be moved, and net
   names in capitals and component names that change with every save
   stay.

**Chosen on 2026-12-24: answer 1.** Asked "Platzierungsdatei neben der
Schaltung (empfohlen) oder GDS mit Nebendateien?" (a placement file
beside the circuit, recommended, or a GDS with its files beside it), the
owner answered: "Übernimm das empfohlene" (take the recommended one).

## 8. Effect on the pins

None: no circuit of the pins is a placement file, and a run without one
is not touched. A test holds that a placement file without a `[place]`
table routes to the layout of its circuit (XOR empty).

## 9. Checks

- Reader: every refusal of section 4 with its message; a file read and
  written again is equal.
- End to end: `benes_4x4_flat` with no instance moved, XOR empty against
  the circuit itself; one instance moved, the run in order and the
  instance at its place in the written GDS; the same through the page in
  a browser (drag, save, load, route).
- The page never writes the loaded file: a test with the directory of
  the circuit read-only.

## 10. Slices

1. The reader takes a placement file (form, errors, the function that
   writes one, the user guide). No page.
2. The page: drag an instance on the grid of the circuit, the nets
   follow, routes of an earlier run are dropped and that is said, undo
   of the last move, "save as" and loading what was saved.
3. A place turns and mirrors: the two keys in the file. No page.
4. The page turns an instance by quarter turns and mirrors it, about
   the middle of its box, and saves what that is in the schematic.
