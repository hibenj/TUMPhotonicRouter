# 0014: A circuit with instances and nets added by hand

Status: **proposal of 2026-12-28, built along its recommendations.**
The owner answered the five questions of section 8 together on
2026-12-29 (the answer and how it is read are there). Slices 1 to 5
of section 7 are built. Written from issue 42 and from section 6 of note
[0012](0012-a-file-for-a-circuit-placed-by-hand.md), which left it for a
note of its own. Section 8 holds what the owner is asked to choose.

## 1. Context

The local page (`python/photonic_router/ui/`) loads a circuit, moves,
turns and mirrors its instances and saves the result as a placement file
(note 0012, alternative B; decision
[0026](../adr/0026-a-circuit-placed-by-hand-is-saved-as-a-placement-file.md)).
A placement file holds places for the instances of a circuit that stays
the file it is. It cannot hold an instance the circuit does not have, or
a net.

Issue 42 names the step after moving: add an instance, remove one, draw
a net between two ports, remove one. Decision 0026 says which file such
a circuit is saved in: the GDS form the reader has (a GDS, a SPICE
netlist `<name>.cir` and a `.toml` beside it; note
[0009](0009-reading-a-gds.md)), with three mends of its reader first.
Where they stand:

| Mend (note 0012, section 3) | State on `main` `47f5cdd0` |
| --- | --- |
| The order of the nets (issue 268) | built: `[nets] order` in the `.toml` (pull request 289). `cascade_12_compact` routes to the layout of its Python form (XOR 0, without and with matching; 2,577.3 and 2,771.2 um² before). |
| A second save (issue 269) | built: the copy of a cell says its kind and settings (pull request 290). Saved and read three times, three circuits keep nets, kinds, input ports, delays, node types and layout. |
| The delay `"auto"` (issue 270) | nothing to build in the reader. Measured: the one difference is a Python table that says `"auto"` for a component that says no length of itself, which becomes 0 without a word (issue 291). The mend is a requirement for the writer: it writes the number the table resolves to. |

What `main` does not have: anything in the package that writes a circuit
as a GDS with its netlist and `.toml`. The tests do it with a helper
(`tests/fixtures/gds_circuits.write_gds_and_netlist`) that writes the
first two files. And the page changes no circuit: `POST /api/placement`
takes moves and turns of instances the loaded circuit has.

What `main` does today with each wish: a net or an instance is added by
editing the Python file or the netlist by hand. The instances of a
circuit given as a GDS cannot be moved on the page at all (user guide,
section 7.4): a placement file that names a GDS is refused.

## 2. Goals and non-goals

- A user adds an instance, removes one, draws a net and removes one on
  the page, saves, loads what was saved and routes it, on the page and
  on the command line alike (`PURPOSE.md` section 4: one circuit, one
  run, whichever entry).
- What is saved is a circuit in a form the reader already reads. No
  third form of a circuit.
- A circuit saved with nothing changed is the loaded circuit: the same
  instances at the same places, the same nets in the same order and
  direction, the same three tables of the path-length analysis, the
  same flags and settings; a run of it gives the layout the loaded
  circuit gives.
- The loaded files are never written over, and a save is whole or not
  there.
- Non-goals: changing the settings of a component (the length of a
  straight); the order of the nets by hand; electrical nets; a PDK
  other than the generic one (issue 181); placement by the router
  (issue 246); a circuit with cells inside cells. Section 7 says where
  each goes.

## 3. Design

### 3.1 A writer of a circuit, in the package

One function of `circuits/` writes a circuit, as the reader returns one
(`Circuit`: schematic, tables, flags, settings), as three files of one
name:

- `<name>.gds`: the placed, unrouted layout (`layout_from_schematic`).
  A cell gdsfactory built says its kind and settings itself; a cell
  that was read from a GDS says them through its copy (pull request
  290).
- `<name>.cir`: one `.subckt` line per cell with its ports, the top
  circuit with one line per instance, and every port no net connects as
  a pin of the top circuit. A name that is no word of a netlist is
  written in quotes (`gds_source.spice_word`). The lines of the
  instances follow the nets, the first end of a net before its second:
  the reader starts a net of which nothing says the direction at the
  end the netlist names first.
- `<name>.toml`: `[flags]` and `[config]` as the loaded circuit has
  them; `[nets] order` with every net in the order of the schematic;
  and under `[kinds]` and `[instances]` what the reader would not
  derive from the first two files by itself.

The last point is the requirement of issue 270, and it is met without a
list of cases: **the writer reads back what it wrote** with the reader,
compares the three tables with those of the circuit it was given, and
writes an entry for each difference (an `internal_delay_um` as the
resolved number, a `node_type`, the `input_ports` of a kind). For
`benes_4x4_flat` that is the two lines `[kinds.mmi2x2]`,
`internal_delay_um = 0.0`. The entries it wrote are handed back to the
caller, which shows them: they are a rule that is said, not a repair
made in silence. Then it reads back once more and compares the whole
circuit: instances, places, nets, their names, order and direction, the
tables. A save that does not come back as the circuit it was given is
removed and refused with what differs.

The tables are compared as the analysis takes them, per instance on a
net: the resolved internal delay, the node type with a gate where none
is written, the ports the light enters by, the side of each end of a
net. Compared as text the two forms never agree (measured on three
circuits: a module leaves out its gates and its input ports, which the
reader writes out; 24 to 75 node types and every component differ as
written, and the routed layouts are equal). The reader of a netlist to fill
in is checked the same way today (`netlist_to_fill_in`).

The three files are written under names that end in `.unfinished`, as a
placement file is, and renamed with the GDS last: the reader finds a
circuit by its GDS, so a save that was interrupted is a `.cir` and a
`.toml` without a circuit, never half a circuit.

`circuits/` owns the form and the refusals. The netlist has one speller,
the writer's; the helper of the tests calls it and stays, because it
also writes what the reader refuses (no `.toml`, nothing read back) and
keeps the order of lines its tests and a case of the yardstick are
written against.

The names of the nets come back as they were, once slice 1 is merged
(pull request 293, open when this was written). On `main` every name of
a GDS circuit is in capitals, as a netlist gives it. `[nets] order`
holds each name as written, and slice 1 has the reader take the name
from there (*added on 2026-12-28, from the review of this note;
measured on the branch of slice 1:* 40, 129 and 81 nets of three
circuits come back under the names of their modules, 0 on `main`; a
routed run with matching is the same either way).

What a saved circuit does not keep, and cannot in this form (note 0012,
section 3, point 4): the name of a component is
`<kind>_gds_<key>_<key>` with keys that change with every save. Nothing
reads it; reports show it. The order of the instances is not kept
either: a layout hands out its instances in an order of its own from
about 100 instances on, whichever form the circuit has, and the reader
takes that order (measured: `cascade_16_compact`, 135 instances, routes
to the same layout from both forms, without and with matching).

What the form cannot hold, found by running the writer of slice 1 over
the 50 public circuits (32 are written, and written again from what
was read): a cell that no gdsfactory function built (`clements_8x8`,
`permutation_synthetic`, seven `elite_*`), and a node type the analysis
does not know (nine `multiportmmi_*` say `"delay"`; issue 294). Each is
refused with the reader's sentence and nothing is written. Module attributes other
than the three tables (`NODE_DEPTHS` and others of the Benes modules)
are written nowhere; the flow reads only the three
(`benchmark_metadata.TABLE_NAMES`).

### 3.2 Which file a save writes

One rule, and the page says which case it is before it saves:

- A Python circuit of which only places were changed (moved, turned,
  mirrored) is saved as a placement file, as today. Nothing of the
  circuit is rewritten, so nothing can be lost.
- Every other save writes the whole circuit as the three files: a
  circuit with an instance or a net added or removed, and any change of
  a circuit that was itself loaded from a GDS.

The second case lifts a refusal of today: the instances of a circuit
given as a GDS can be moved on the page, because a move is then saved as
the whole circuit under a new name, not as places over the user's file.

A circuit loaded from a placement file and then given a net is saved
whole: the places of the placement file are in the schematic that is
written.

### 3.3 What the page does

The page holds the changes since the circuit was loaded, as it holds the
moves today, and sends them with the save; the server applies them to
the schematic of the loaded circuit and hands that to the writer
(`ui/placing.py` grows the turning of changes into a schematic; the
writer knows nothing of the page). A run routes what is saved, so
"Route" stays off while something is not saved, and the routes of the
last run are dropped at the first change, as for a move.

- **Draw a net.** With "Draw nets" on, a press on a port and a press on
  a second port make a net. Refused at once, with the sentence the
  reader would give: a port that is an end of a net already, the same
  port twice, a port that is not optical or not of the router's width
  and layer. The direction is not asked: the reader points a net along
  the light by what is known of the two components (note 0009, section
  6), and the page draws it as the reader will. The net is named
  `net_<n>` and is the last in the order.

  *As built (slice 2), and where it differs from the proposal:* the
  page does not know the reader's rule for the direction, which asks
  the tables of the circuit; it shows a drawn net from the port
  pressed first to the one pressed second, marked "(drawn)", and the
  save points it along the light. Measured on 2026-12-30: drawn from
  `b,o1` to `a,o2`, shown so until saved, then `a,o2` to `b,o1`. And
  a port of another width or layer was refused by the save alone,
  since the page was sent the type of a port and nothing else; since
  2026-12-30 the server sends with every port why no net ends at it
  (`gds_source.why_not_joined`, the one place of the rule), and the
  page refuses it when it is pressed, as proposed. 15 of the kinds
  the PDK offers have such a port beside one the router joins.

  The page held four sentences of the server and its pattern of a
  name as copies. Since 2026-12-30 it holds none: `ui/rules.py` has
  each sentence as a function the server refuses with, and sends the
  page the pattern and the sentences with every loaded circuit
  (`rules` of `GET /api/circuit`); the page fills in what a sentence
  is about. Left with the page: the number of a drawn net (`net_<n>`),
  which it needs before anything is saved and counts as the server
  does, held by a browser test.
- **Remove a net.** The picked net, by a button and the Delete key.
- **Add an instance.** From a list of kinds, placed at the middle of
  the view and picked, then moved and turned like any other. Its name
  is proposed (`<kind>_<n>`), can be typed over, and is of letters,
  digits and `_` and one that no instance has, without regard to case.
  It is a copy of an instance the circuit has: its component, its
  settings and that instance's entries in the tables (its node type,
  its internal delay); a kind for which the matching lacks an entry is
  reported by a run with matching, as for any GDS circuit.

  *As built (slice 3), and where it differs from the proposal:* the
  proposal placed the instance where the pointer is released; it is
  put at the middle of the view, which needs no drag out of a list and
  works by the keyboard. The proposal allowed every word of a netlist
  as a name; a word may hold a comma, and an end of a net is written
  `<instance>,<port>`, so the name is narrowed to letters, digits and
  `_`. The proposal gave the tables "what the reader derives for its
  kind"; the reader derives nothing for a Python circuit, whose tables
  are per instance, so the entries of the copied instance are taken,
  which for a circuit read from a GDS is what its kind has unless the
  `.toml` says otherwise for that one instance.
- **Remove an instance.** The picked instance with the nets that end at
  it; the page says how many nets go with it before it removes them
  (on the button), and which went, after. Its entries in the tables go
  with it. The nets that stay keep their order.
- **Undo** takes back change after change, of every kind, in one list.

Each operation is told to the server only at the save. What the page
needs to draw a kind that the loaded circuit does not have (its box,
outline and ports) is asked from the server when the list is opened.

### 3.4 Who owns what

The reader owns what a circuit is and every refusal of one. The writer
owns the three files. The page proposes changes and shows refusals; the
checks it makes at once (a port taken, a name taken) are the reader's
sentences, and the save is refused by the reader again if the page let
something through.

## 4. Alternatives considered

- **E, changes in the placement file** (`[add.<instance>]`,
  `[remove]`, `[net.<name>]` over the circuit it names). The smallest
  file, and nothing of the loaded circuit is rewritten: no keys in the
  names of components. Not taken: every operation that follows needs a key of
  its own (the settings of an added component, its delay, where a new
  net stands in the order), so the file grows into a second way of
  writing a circuit, laid over the first; and an edit refers to a
  circuit that may change under it. It also cannot hold a change of a
  circuit loaded from a GDS without moving the user's file. Decision
  0026 chose the GDS form for this step; this note finds no measurement
  against it.
- **F, the netlist YAML of gdsfactory** (instances with settings,
  placements, nets). Human-readable, and names keep their case. Not
  taken: a third form for the reader (note 0008 has one reader for two
  forms), with no place for the tables of the path-length analysis, and
  it holds only cells a function of the PDK builds, so a circuit loaded
  from a user's GDS could not be saved in it.
- **C, a Python file written by the page.** Rejected in note 0012: a
  generated file that is then kept by hand, and code the page would
  run.
- **Always the three files, also for a move.** One rule fewer. Not
  taken: decision 0026 holds for a move of a Python circuit, where the
  placement file loses nothing and the three files change every name.

## 5. Effect on the pins

None expected. No pinned circuit is written by the writer, and the
reader changes in nothing: the two mends it needed are in `main` and
moved no pin. The writer's own check (section 3.1) is what holds that a
saved circuit routes as the loaded one; a test routes three circuits in
both forms and compares the layouts.

## 6. Checks

- The writer: every public benchmark circuit the form can hold is
  written and comes back equal (instances, places, nets, names, order,
  direction, the three tables as the analysis takes them), by the
  writer's own comparison; a circuit read from a GDS is written
  again and comes back equal; `benes_4x4_flat`, `cascade_12_compact`
  and `heater_s_mod` route to the layout of their Python form, without
  and with path-length matching (XOR 0 on every layer).
- A save that is interrupted leaves no circuit; a save never writes a
  loaded file (the directory of the circuit read-only).
- The page, in a browser: each operation, its refusals with the
  reader's sentence, undo, save, load, route; a circuit with a net
  added routes that net.
- Issue 270 closes with the first check.

## 7. Slices

1. The writer in `circuits/`, with its read-back, and the tests on it;
   the helper of the tests spells its netlist through it. No page.
   (Pull request 293.)
2. The page removes and draws a net; such a circuit is saved whole and
   loaded again. Built: `ui/changes.py` turns the changes into the
   schematic, `POST /api/changes` saves it.
3. The page adds an instance of a kind the loaded circuit has, and
   removes one. Built: `Changes.added` and `Changes.removed_instances`
   in `ui/changes.py`, sent with the same `POST /api/changes`.
4. A circuit loaded from a GDS is moved on the page and saved whole. A
   file whose top cell draws shapes of its own (a frame) was refused
   here until the writer put them back into the top cell, which it
   does now (below, "The shapes of a top cell"). Built before slice 3,
   so that what the page saved whole
   can be worked on: `placing.placing_of` no longer refuses a GDS and
   says `whole` for it, the page then sends every save to
   `POST /api/changes`, and proposes the next number as the name.
5. Kinds of the generic PDK that the circuit does not have, with their
   default settings. Built: `ui/pdk_kinds.py` offers the kinds that are
   built as an instance of a schematic without a setting of the user's
   and have at least one port the router joins, by the reader's rule
   (`gds_source.why_not_joined`, the one place of it); the page asks
   for them when the list is first used (`GET /api/kinds`, then
   `GET /api/kind` for the one that is added) and says how many are
   left out and why. Such an instance has no entry in the tables. No
   circuit is refused that was not: only a net is refused, as before.
   Measured on 2026-12-29 with the gdsfactory of that day: 325 kinds,
   148 offered; each offered kind added to a circuit of two straights,
   turned and mirrored, saved and read: 143 come back with the box,
   the ports and the outline the page drew, 3 with an outline that
   differs (`ring_double_bend_coupler`, `ring_double_pn`,
   `ring_single_bend_coupler`), and for 2 the writer writes nothing
   (`die_frame_phix`: a cell that names no function; `ring_single_pn`:
   shapes that differ by 4 and 19 square dbu). Since 2026-12-30 a
   kind whose cell names no function is not offered, which is seen
   when the kind is built: 147 offered. That `ring_single_pn` does
   not come back is seen only by writing it; a write of every kind
   when the list is first asked was measured at 0.03 s a kind on 13
   small kinds (about 4 s more on the 6 to 7 s of the first asking,
   and more for the large ones) and is not done. The write is tried
   for the one kind that is added (`pdk_kinds.why_not_saved`, asked by
   `GET /api/kind`): the page refuses `ring_single_pn` when "Add" is
   pressed, with the writer's sentence.

**The shapes of a top cell.** Built after the five slices: the writer
writes the shapes of the instance `shapes_of_the_top_cell` flat into
the top cell, where the instance stands, and gives it no line in the
netlist (`gds_writer.write_circuit`); what is read back is compared,
layer by layer, with what the layout drew before the instance was
taken apart. The page shows the instance, moves and removes it, and
does not offer it beside "Add"; a copy of it is refused. Measured on
2027-01-02 with four straights, two nets and a top cell that draws a
strip on 1/0, a frame on 99/0 and a path on 3/0: the run of the given
file and the run of the saved circuit give one layout on every layer;
with the strip across a net both end with the same `No route found`.
Limit: the reader reads no text, so a label of the top cell is not
in the saved circuit, and the save says how many the file held
(`gds_writer.what_is_not_kept`). The way back is a reader that takes
the texts with the shapes (`gds_source._flat_copy`); then the writer
carries them without a change of its own.

Left for later, each with its place in issue 42: the settings of a
component (proposed in note
[0015](0015-the-settings-of-a-component-on-the-page.md)); the order
of the nets by hand; a PDK of the user's (issue 181); what a Python
table that says `"auto"` for a component without a length should give
(issue 291).

## 8. For the owner to choose

These are questions of the file a user gets and of how the page is
used. Each has a recommendation. Nothing was built before the answer
below.

**The answer, 2026-12-29.** The five questions were put to the owner
with their recommendations and the remark that "take the
recommendations" would do. The answer, word for word: "ok passt, mach
so weiter". *How it is read (a reading, not the owner's words):* the
five recommendations are the way that is built along. No question was
chosen one by one, so there is no decision record; each of the five can
be turned back until the owner confirms it by itself or a version
fixes it.

1. **Which file a save writes** (section 3.2). Recommended: the page
   chooses by what was changed (places of a Python circuit: a placement
   file; everything else: the whole circuit as `.gds`, `.cir` and
   `.toml`) and says which before it saves. The other way: every save
   asks the user which of the two.
2. **What a whole saved circuit looks like** (section 3.1). It is three
   files of one name in the directory the server was started in, and
   the names of its components carry keys that change with every save
   (the names of its nets stay as they were). That follows from
   decision 0026; alternatives E and F of section 4 avoid it and were
   not taken for the reasons there. Recommended: keep the decision.
3. **Which kinds can be added first** (section 3.3, slices 3 and 5).
   Recommended: first only kinds the loaded circuit already has, with
   the settings they have there; the kinds of the PDK with their
   default settings in a later slice. The other way: the PDK's list
   from the start, which needs an answer to what settings a new
   component has.
4. **Removing an instance that has nets** (section 3.3). Recommended:
   the page says how many nets go with it and removes them with it, as
   one step that undo takes back. The other way: it is refused until
   its nets are removed one by one.
5. **Moving the instances of a GDS** (section 3.2, slice 4).
   Recommended: allowed, saved as a whole circuit under a new name; the
   user's file is not touched. The other way: stays refused, and only a
   circuit the page itself saved can be changed.
