# 0009: Reading a circuit from a GDS

Status: **proposal of 2026-12-10.** Decided by the repository owner: the
sources of a circuit (decision
[0009](../adr/0009-a-circuit-is-read-from-python-or-a-gds.md)), the
netlist beside a GDS and which GDS is built first
([0010](../adr/0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md)),
and the internal delay of a component
([0012](../adr/0012-the-internal-delay-is-the-physical-length.md)).
Directions of the owner are marked as such in the text with their date.
The rest is not agreed.
Built: slice 1 (pull request 152), the reader of slice 2
(`python/photonic_router/circuits/gds_source.py`), slice 3 in it,
slice 4 (`python/photonic_router/circuits/declarations.py`), slice 5
(`python/photonic_router/circuits/derived_tables.py`), the guard of
section 7, slice 7
(`python/photonic_router/circuits/description.py`) and slice 8 (the user
guide, section 7.1, with the example `docs/examples/own_gds/`).
The result as the file with the routes added, tried by hand with slice
2, is built (`python/photonic_router/circuits/gds_result.py`): see
section 4.
Written from
[issue 41](https://github.com/hibenj/TUMPhotonicRouter/issues/41). It
takes over slice 4 of note
[0008](0008-one-reader-for-a-circuit.md) and replaces what that note's
section 9 proposes for the tables of a GDS.

## 1. Context

Note 0008 built one reader for a circuit and reads a Python file by name
or by path. A first reader for a GDS was written on 2026-12-10 and not
submitted. It rebuilt every cell with the function of the active PDK and
handed the flow no tables. Reading it again showed three gaps:

- It cannot read the repository's own Benes circuit from its GDS in a
  fresh process: the switch cell is a cell of the benchmark module and
  not of the generic PDK. Its end-to-end test passed only because the
  same test had routed the Python circuit first.
- A circuit with path-length matching does not route from a GDS, because
  the three tables of the matching (`NODE_TYPES`, `INTERNAL_DELAYS_UM`,
  `INPUT_PORTS_BY_COMPONENT`) are missing.
- A net of a SPICE netlist has no direction and the netlist no declared
  order of nets; the flow depends on both (`routing/route_jobs.py`: the
  first port is the start of the search; `records/route_order.py`: depth
  along the direction, then the order of declaration).

The owner, 2026-12-10: "bitte nimm dir immer mehr zeit um solche sachen
gut zu lösen. also gerade der read in. welche information braucht man.
welche kann durch was abgedeckt werden. wir wollen natürlich eine
möglichst nutzerfreundliche eingabe" (take the time to solve this well:
which information is needed, what can cover it; the input is to be as
easy for the user as possible).

The measurements behind this note were made by hand on 2026-12-10 with
gdsfactory 9.51.0, kfactory and KLayout 0.30; their scripts are not in
the repository. Each slice turns the ones it rests on into tests.

## 2. Goals and non-goals

- A user of gdsfactory routes a GDS by naming it; in the best case they
  write the netlist and nothing else (goal 5 of `PURPOSE.md` section 4).
- What can be neither read nor derived is asked for by name, with the
  place to write it; no value is guessed without a word (goal 1).
- No routed result of an existing benchmark moves (goal 2).

Not part of this note: a GDS of another tool and a routed GDS (cases B
and C of note 0008, section 9); the technology values of a PDK other
than the generic one (section 7 adds a guard only); how a Python circuit
is read.

## 3. Which information the router needs, and what covers it

"Types" is what the user writes. The best case is a circuit of
components the router knows, the worst one of components it does not.

| Information | From a GDS | User types: best / worst |
|---|---|---|
| Components, their names and places | the instances of the top cell and their transformations | nothing |
| Shapes and ports of a cell | the file (ports from gdsfactory's information in it), or the PDK when one is given (section 4) | nothing |
| Nets | the netlist `<name>.cir` | the netlist |
| Direction and order of the nets | derived (section 6) | nothing |
| Kind of a component | the name of the function that built the cell, which the file holds | nothing |
| Ports the light enters by, per kind | the table `port_roles.INPUT_PORTS_BY_COMPONENT` | nothing / one line per unknown kind |
| Internal delay, per instance | derived from the settings in the file (section 5) | nothing / one line per unknown kind |
| Inputs and outputs of the circuit | derived from the nets and the input ports | nothing / one line where the rule is wrong |
| Bend radius, clearance, what the run does (matching, electrical routing, crossings) | flags, as today | lines in `[flags]` |
| Waveguide width and layer, obstacle layers | fixed in the code (section 7) | cannot be set |

The three "worst" lines are needed only when path-length matching is on.

gdsfactory turns the name of a component into the name of its function
when an `Instance` is made (`grating_coupler_te` becomes
`grating_coupler_elliptical_trenches`), so the kind a GDS holds is the
string a Python circuit already carries, and the built-in table fits
both.

## 4. The shapes and ports of a cell: from the file, or from a PDK

Direction of the owner, 2026-12-10: "am ende sollen genau die pdk zellen
mit namen etc abgebildet sein. also man sollte auf jeden fall ein pdk
providen können. wenn nicht provided können wirs direkt auslesen" (in
the end exactly the PDK's cells with their names are to be there; a PDK
can be given; without one the file is read directly). This replaces the
direction of the same morning (ask for the PDK, then offer to go on
without it): the flag is the answer, and no question is asked.

- **Without a PDK (the default).** For each cell an instance of the top
  cell uses, the reader takes the shapes of all layers and the ports as
  the file holds them and registers the cell in the active PDK under a
  name of its own that begins with the kind. The function name is the
  kind and nothing else. Measured for `heater_s_mod`: the layout equals
  that of the Python circuit, all 346 ports and the shapes of all seven
  layers. The cell is copied flat: a copy with its sub-cells hid the
  PDK's cells of the same names, and the next build of `mzi` failed.
  Added on 2026-12-28 (issue 269): the copy is built by no function, so
  a circuit that was read from a GDS and written as a GDS again was
  refused at its second reading ("does not say which gdsfactory
  function built it"; `benes_4x4_flat`, `cascade_12_compact` and
  `heater_s_mod` on `main` `6df9a241`). The copy now says the kind and
  the settings of the cell it copies in its `info`
  (`photonic_router_kind`, `photonic_router_settings`), which is
  written with it, and the reader takes the kind of a cell from its
  function or, without one, from that entry (`gds_source._kind_of`).
  Not by giving the copy the function's name: gdsfactory then takes an
  instance by the function, and the second save wrote the PDK's cell in
  place of the file's (measured; the same shapes on these three, not on
  a file whose cell differs). Saved and read three times, the three
  circuits keep their nets, kinds, input ports, delays, node types and
  layout; the names of the components change with every save, since
  they carry a key of the file.
- **With `--pdk <python module>`.** The reader activates that PDK and
  builds each cell with the function and the settings the file names.
  The built cell must have the ports of the file; a function the PDK
  does not have, or other ports, ends the run with a message that names
  the cell. The whole circuit is read one way, never mixed.
  Not built, and set back on 2026-12-14: the owner took over the
  recommendation to build it after the fixes of wrong results and the
  rework of the path-length matching ("übrenimm die empfehlungen", said
  to three questions with one recommendation each). Set back, not
  dropped: issue 181 holds the design of the flag, what was measured for
  it and what has to be true before it is built, and stands in the
  milestone "First stable release". Until then a GDS is read without a
  PDK, as the first point says.

Built (`circuits/gds_result.py`), after a trial by hand on 2026-12-14:
the routed GDS of a GDS circuit is the user's file with the routes
added. The shapes of the routed top cell (waveguides, wires and pads)
and its instances that are no copy of a cell of the file (the
crossings) are put into the top cell of the file. The result draws what the router's own layout draws, on
every layer (held by tests for `benes_4x4` with crossings and
`heater_s_mod` with the electrical routing), and holds the cells of the
file unchanged, with their names, their inner structure and their
texts, under the top cell's own name. The flat copy is a stand-in
during routing only. A cell the router adds under a name the file uses
gets a suffix. When the routed layout does not hold one copy for each
instance of the file at its place, when the database unit of the file
is no whole fraction of the routed layout's (the routes would be moved
onto the coarser grid), or when the router added an array, the router's
own layout is written and a warning says so; no stage does the first or
the last today. The tile router was tried on `benes_4x4` from its GDS
in a review (file with the routes written, same shapes). `--show-klayout` still shows the
router's own layout.

A shape the top cell of the file draws itself (a frame, a marker) is no
component: the reader hands it on as one more cell without ports, so
that the result holds it and the router keeps clear of it where it is on
a layer the router takes obstacles from (the waveguide layer and, with
the default settings, the heater and metal layers). The placement
analysis and the check of overlapping instances pass over an instance
without ports, so a frame around the chip does not count as a component.
Open ([issue 154](https://github.com/hibenj/TUMPhotonicRouter/issues/154)):
the preplaced crossing tiles take their grid origin from the bounding
box of the whole layout, so a frame moves them off the routing grid.

Alternative not taken: always rebuild from the PDK (the first reader).
It needs the PDK installed in the same version for every circuit, routes
shapes the user did not hand in, and cannot read a cell of the user's
own script.

## 5. The tables of the path-length matching are derived

Direction of the owner, 2026-12-10: the kind is read from the GDS, and
what cannot be derived "muss eben dann provided werden" (has to be
provided then); the run stops and says what is missing rather than
applying a rule of thumb.

The reader derives the three tables for a GDS circuit and keeps a list
of what it could not derive. The flow reads that list after the load:
with path-length matching on and the list not empty, the run ends before
anything is routed, with one message that holds every gap and the lines
to paste. With matching off a gap is no error.

- **Input ports of a kind**: the `.toml`, else the built-in table, else
  not known.
- **Inputs and outputs of the circuit**: an instance whose kind is an end
  of the circuit (a coupler: no input ports) is an input when its net
  arrives at an input port and an output when it leaves an output port.
  The extraction of the private layouts has a rule of the same idea
  for its own kinds (`python/photonic_router/gds/gds_circuit_rebuild.py`); the two are
  not one function (see the list of slice 5 below). Measured: it gives the 16 declared
  inputs and outputs of `cascade_8_compact` and of `heater_s_mod`.
- **Internal delay**: the `.toml`, else 0 for an end of the circuit, else
  a rule per kind from the settings in the file (an MMI: body and two
  tapers; a straight or a heater: its length; the two rules the
  extraction has for its own cells), else the cell's own `info` with a
  warning, else not known. The rules move to one place that the
  extraction and the reader both call. Decision 0012: the delay is the
  physical length. The handwritten tables of the cascades and of
  `heater_s_mod` said 0 for an MMI where the rule says 25.5 um for the
  default one; since decision 0013 they say 25.5 um too.

`"auto"` is not used by the reader: it builds the component without the
settings of the instance, so a heater of 500 um gets the 320 um of the
default (measured).

What the user writes when something is not known, in `<name>.toml`
beside the GDS, per kind and not per instance:

```toml
[kinds.my_phase_shifter]
input_ports = ["o1"]
internal_delay_um = 200.0

[instances.gc_spare]
node_type = "sink"
```

An entry of an instance wins over one of its kind, which wins over the
table and the derivation. An unknown table, key, kind, instance or port
is an error that names the file and what is known; until slice 4 any
table other than `[flags]` and `[config]` was passed over. This replaces the
three tables note 0008, section 9, proposed for the `.toml`: two of them
are keyed by instance, and `cascade_8_compact` would need 63 lines where
this needs none.

Built with slice 4 (2026-12-14): the two tables are read
(`circuits/declarations.py`) and checked against the file, and what they
say is the circuit's tables: `input_ports` of a kind under the name the
schematic gives the component, `internal_delay_um` of a kind for each of
its instances, and the entries of an instance over those of its kind.
A name at the top of a `.toml` that is no table read for its circuit
ends the run, for a Python circuit too. A `node_type` of `input`,
`output` or `sink` points the nets of its instance (section 6).

Built with slice 5 (2026-12-14): the three tables are derived for every
instance a net touches (`circuits/derived_tables.py`), and the flow ends
a run with matching on, before it routes, with the entries of the
`.toml` that are missing. Each line to paste has a `?` where its value
belongs. Held by tests: for `heater_s_mod` and `cascade_8_compact` read
from their GDS without a table written, the 16 inputs and outputs and
the delay of every instance on a net are those of the Python module;
`cascade_8_compact` routes with its 26 groups matched; for `benes_4x4`
one entry is missing (`input_ports` and `internal_delay_um` of its
switch). Tried by hand: `heater_s_mod` is not matched; its matching
fails in the reader's order of nets, and the Python module fails the
same way in that order
([issue 40](https://github.com/hibenj/TUMPhotonicRouter/issues/40)).
The rules of the delay are in one place,
`gds/gds_circuit_components.internal_delay_um_by_rule`, which the
extraction of the private layouts calls; what the extraction gives its
own kinds is as before.

Chosen while building slice 5 and not agreed with the owner:

- A rule of the delay is tied to a kind by name: `mmi1x2`, `mmi2x2`,
  `straight`, the two straight heaters, and the arm pair and the
  directional coupler of the extraction. A setting `length` of another
  kind is not taken. Measured on the generic cells: of a `spiral` it
  is 100 where the light travels 2635.8, of a `coupler` 20 where it
  travels 40.4.
- The step "else the cell's own `info` with a warning" of the list
  above is not built. A length taken from a weaker source while the run
  goes on is a second way, which has to be a named and counted fallback
  (`docs/ARCHITECTURE.md`, 2.17), and a wrong length that nobody wrote
  is the worst outcome of this reader. The length a cell says of itself
  is shown in the line that asks for the delay, for the user to take.
- A line to paste has `?` for its value and is no TOML until it is
  filled in, so a pasted line is never taken for an answer.
- A kind that stands for cells with different optical ports and is not
  in the built-in table cannot be declared (`[kinds]` has one entry per
  kind): the message says so. `multiportmmi_8x8` is such a circuit, by
  its kind `mmi`.
- An end of the circuit whose net meets a port without a side (another
  end) is listed as missing; nothing is assumed for it. An instance the
  `.toml` calls an input, an output or a sink decides for the end at
  the other side of its net before the port does.
- An instance that no net touches gets no entry and is not asked for.
- The rule for the inputs and outputs is not the function of the
  extraction (`_coupler_node_types`): that one knows its couplers by
  the kinds of the extraction and lets the last net decide, this one
  takes every kind without input ports and asks all nets to agree. One
  function for both is open.
- The guard of section 7 is not in this slice; it is a change of its
  own.

Seen while measuring and left as it is: the modules `benes_4x4_flat`
and `multiportmmi_8x8` declare a delay of 0 for components whose
physical length the file gives (25.5 for an `mmi2x2`, 200 for a
heater). Their pins rest on the declared values.

Chosen while building and not agreed with the owner; each is narrower
than the text above:

- `input_ports` names optical ports of the cell; an electrical port is
  refused. Naming every optical port is refused too: the light could
  not leave, and an end of the circuit is written `input_ports = []`.
- An entry `input_ports` is refused when the components of its kind in
  the file do not all have the same optical ports (`mzi` is the kind of
  the 1x1 and of the 2x2). Such a file cannot be given input ports for
  that kind yet; an entry per instance would be the way.
- `internal_delay_um` is a finite number, 0 or more.
- `[kinds]` and `[instances]` are read for a GDS only, and so is `[nets]`
  (section 6). In the `.toml` of a Python circuit they are an error that
  points to the tables of the module, so one circuit has one place for
  them.
- An entry of a kind that the file has no component of is an error and
  names the kinds of the file. A `.toml` cannot be shared by several
  GDS files with different kinds; none was asked for.
- The name of an instance is matched as written, capitals included,
  while the netlist is matched without regard to case; the message
  names the instance that differs only in case.

## 6. Direction and order of the nets

- **Direction.** A net points from an output port to an input port, by
  the input ports of section 5. A net without a role at either end
  starts at the end the netlist names first; the report counts them. In
  the 29 benchmark modules tried, no written net would be turned by this
  rule. Built with slice 3 for the kinds in the table of
  `port_roles.py`, and only for a cell that has exactly the optical
  ports the table lists for its kind: the kind is the bare name of the
  building function, and `mzi` is the 1x1 of the table and the 2x2
  whose `o2` is an input. A kind the table does not hold (the switch of
  `benes_4x4`: 4 of its 16 nets come back against the Python module)
  gives no role without an entry `[kinds.<kind>]` with `input_ports` in
  the `.toml`; with `input_ports = ["o1", "o2"]` for that switch all 16
  nets are those of the Python module (slice 4). An entry in the
  `.toml` wins over the table. Before the ports, an instance that the
  `.toml` declares an `input`, an `output` or a `sink` decides: the
  light leaves an input and ends in the other two. The count in the
  report comes with slice 7. Nothing later in the flow corrects the
  direction: the path-length graph asks the same two rules in the same
  order (`path_length_graph.source_is_first_by_node_type`,
  `port_roles.source_is_first`), of the tables the reader returns, and
  keeps the reader's direction where they say nothing. Held by a test
  on `benes_4x4`: the graph of the circuit read from the GDS has the
  16 edges of the graph of the Python module.
- **Order.** The order in which the nets first appear on the instance
  lines of the netlist, top to bottom and left to right. KLayout's own
  order puts the pins of the top circuit first; its reader numbers the
  instance lines in file order and the ports of a line from the left,
  and the reader sorts by these two numbers.

A circuit from a GDS is therefore the same circuit as its Python twin,
and not always the same routed result: a Python module declares its
nets in any order, a netlist only in orders that follow its lines, and
the names of its nets are in capitals. The test builds the Python twin
with its nets in the reader's order and names, and requires the same
result from both.

Added on 2026-12-28 (issue 268): a netlist can say only the orders that
follow its lines, since one instance line brings up to all the nets of
its ports at once, in the order of the ports. Measured on `main`
`f8a1919f`: a Python circuit written as a GDS and read back has 0 of 40
(`benes_4x4_flat`), 0 of 128 (`benes_8x8_flat`) and 4 of 129
(`cascade_12_compact`) nets at the place the module declares them at,
and on the third the routed layout differs. So the `.toml` beside the
GDS may give the order: a table `[nets]` with the one key `order`, a
list of the names of all nets of two ports, each once, matched without
regard to case (`gds_source._in_the_declared_order`). With it the three
circuits have every net at its place. Without it the order is the one
above, for every file there is: `main` refused a name `nets` at the top
of the `.toml`, so no file holds one. It is the same reader reading one
entry more, not a second order made up by the reader: the order is
still what the circuit declares. *Added with the writer of a circuit
(`circuits/gds_writer.py`, note 0014):* a net that `order` names has
its name as `order` writes it. The netlist gives every name in
capitals, `order` is matched without regard to case and refuses two
names that differ in case only, so the spelling of `order` is the one
spelling a net has; 40, 129 and 81 nets of three circuits come back
with the names of their modules (0 before). Not in the netlist, because SPICE has
no place for it that KLayout's reader hands on (comments are dropped,
the pins of the top circuit are the open ends).

Alternative not taken: sort the nets by name or place. The order within
a depth is a setting of the router (`--net-order`); a second order in
the reader would be a second way for one thing.

## 7. The guard for another technology

The router draws every waveguide 0.5 um wide on layer (1, 0), and only
shapes on that layer and on six heater and metal layers are obstacles
(`routing/options.py`, `routing_layers.py`; corrected 2026-12-14, the
sentence said "the layers of the generic PDK"); the verifier reads the
same list. A component on another layer would be seen by neither, and the run
would say `ok=yes` with a waveguide through it. The reader is the first
place that can see this: an optical port of a net that is not 0.5 um
wide on layer (1, 0) ends the run, and a cell without a shape on that
layer is a warning. Making the values settable is a piece of work of its
own, with its own note.

Built (2026-12-14) in the reader (`circuits/gds_source.py`,
`_check_the_technology`). Measured before: every optical port of
`heater_s_mod`, `cascade_8_compact` and `benes_4x4` read from their GDS
is 0.5 um wide on layer (1, 0), and every cell has a shape there. The
width and the layer are those of `routing/options.RealizationOptions`.
Chosen while building and not agreed with the owner: only the ports
that a net uses are asked, a port the router does not have to join may
be any waveguide; a net at a port that is not optical (an electrical
port, the vertical port of a grating coupler) is refused the same way;
the warning is for the kinds on a net and is said once per kind in the
load step of the run; the message names the first eight ports and
counts the rest.

What the guard does not see: a cell whose port is 0.5 um on (1, 0) and
that draws on a layer which is no obstacle. A `straight` of the cross
section `rib` is read without a word, and its slab on (3, 0) is no
obstacle. The refusal is also met inside the generic PDK: the wide end
of a `taper` is no port the router joins.

## 8. What the user sees

- `python routing_flow.py chip.gds`, with `chip.cir` and, when needed,
  `chip.toml` beside it. The ending of the netlist is `.cir`.
- At every load of a GDS a few lines say what was read and derived:
  instances, nets, inputs and outputs, what is missing, the warnings.
- `--describe-circuit true` prints the full report (the kinds with their
  input ports and delays and where each comes from, the technology
  values and where each comes from) and routes nothing. Without a
  netlist it prints one to fill in.
- A wrong input ends the run with `error: <message>` and exit code 2,
  not a traceback. Every message names the file and what was expected.

**Built with slice 7** (`circuits/description.py`, `netlist_to_fill_in`
in `circuits/gds_source.py`, the switch in `cli.py`, the lines in the
load step of `flow.py`).

The load step of a run of a GDS says, in two to four lines: the two
files with the number of instances, kinds and nets; the number of
inputs and outputs of the circuit (and of sinks and of undecided ends,
when there are any); the number of nets of which the direction is not
known, when there are any; the number of entries missing for
path-length matching, when there are any, with the switch that shows
them. The warnings follow as before.

`--describe-circuit true` prints, and routes nothing:

- the three files (for the `.toml` whether it was read or is not
  there), the number of instances, kinds and nets, and the number of
  nets of which the direction is not known;
- for each kind on a net its input ports and its internal delay, each
  with what says it: `the .toml, [kinds]`, `the .toml, [instances]`,
  `the built-in table`, `the settings of its cell`,
  `an end of the circuit`, or `not known`. Instances of one kind with
  different values are counted per value: one kind stands for cells
  with different ports (`mzi`), and one instance may have a delay of
  its own;
- the kinds on no net, of which nothing is asked;
- the ends of the circuit by name: inputs, outputs and sinks with what
  says each (the `.toml`, or the component at the other end of its
  net), the ends the `.toml` gives another type, and the undecided
  ones with what decides them;
- the width and layer of the waveguide and the obstacle layers, as
  fixed in the router, with the flag that leaves the heater and metal
  layers out;
- what is missing for path-length matching, as the lines to write, and
  the warnings.

For a GDS without a netlist the switch prints a netlist in which every
port has a net of its own, with comment lines that say how to join two
ports and which ports the router joins. The netlist is read back with
the file before it is printed, so a file the reader refuses gets the
reader's error and no netlist, and so does a file with a name a SPICE
netlist does not hold. Two names that would read the same get a number
(`h_l_e1` of the heater `h`, `h_l_e1_2` of the pad `h_l`). Saved as it
is printed, the netlist is read as a circuit without nets. An empty
netlist counts as none, so the output can be sent to the netlist's own
path (`... --describe-circuit true > chip.cir`; the shell makes the
empty file before the program runs).

The switch checks the command line and the configuration as a run
does, and it is refused in the `[flags]` of a `.toml`, where it would
turn every run of the circuit into a report.

Chosen while building slice 7 and not agreed with the owner:

- The netlist goes to the standard output, alone, and the program
  writes no file.
- The switch ends the program with exit code 0, also when something is
  missing for the matching: the report is what was asked for.
- For a Python circuit the switch is refused (`error:`, exit code 2).
  Its tables are declared in its module, so nothing is derived that
  the report could show; a report of a Python circuit is not built.
- The technology values have one source today (they are fixed in the
  router), which the report says once instead of per value.
- The report counts the nets of which the direction is not known and
  does not list them. The count holds the nets of which nothing says
  the direction and those of which both ends say the same.
- The report does not tell an undecided end that follows once the
  input ports of a kind are written from one that needs a `node_type`
  of its own; it names both ways for all of them.

## 9. Effect on the pins, and checks

No pinned circuit is read from a GDS, so no pinned number moves. Two
slices touch every circuit: the form of an error (only runs that fail
already change) and the refusal of an unknown table in a `.toml` (every
`.toml` of the repository holds `[flags]` and `[config]` only; the
private circuits are checked before the merge).

Held by tests: the layout of a GDS circuit equals that of its Python
twin (ports, and the shapes of every layer); `benes_4x4` is read from
its GDS in a fresh process; the derived tables equal the declared ones
for `cascade_8_compact` and `heater_s_mod`, for the inputs and outputs
and for every instance on a net; one test per message.

## 10. Slices

1. Errors of the reader are one kind of error, shown without a
   traceback.
2. The shapes and ports from the file; the trial of the result as "the
   file with the routes added".
3. Direction and order of the nets.
4. `[kinds]` and `[instances]` in the `.toml`, read and checked.
5. The tables derived, the delay rules in one place, the stop when
   something is missing. The guard of section 7 is a change of its own
   after it, and is built.
6. `--pdk`. Set back on 2026-12-14 (section 4); issue 181.
7. The report and `--describe-circuit`. Built.
8. Documents: a guide "route your own GDS" with a worked example.
   Built: section 7.1 of `docs/USER_GUIDE.md` and
   `docs/examples/own_gds/`; `tests/e2e/test_user_guide_own_gds.py` runs
   its commands and compares what the guide quotes.

Later, each its own work: the technology values; a heater of an unknown
kind; a GDS of another tool; the tables of a Python circuit that
declares none.

## 11. Open

- Found with the worked example of slice 8: a splitter used backwards
  as a combiner (`mmi1x2` with the light entering at `o2` and `o3`)
  cannot be said. The input ports are a value of the kind, so the
  coupler behind such a combiner is derived as an input and its nets
  have no direction; `node_type` of the coupler can be written, the
  direction of the nets at the combiner cannot.
- Found with the same example
  ([issue 172](https://github.com/hibenj/TUMPhotonicRouter/issues/172)):
  whether a net at the lower input of an `mmi2x2` routed depended on
  the height of the coupler on the grid. Fixed on 2026-12-14: two close
  ports get the lanes that belong to them. The example was placed where
  it routed before and is left there.

- Tried by hand (slice 5), in no test: `heater_s_mod` from its GDS and
  its Python module with the nets in the reader's order end the
  path-length matching with the same error. Not measured for a circuit
  that is matched: that the two route to the same result (the layout
  was compared, and `benes_4x4` without matching).
- Tried by hand for `heater_s_mod`: the electrical router on cells the
  reader registers (21 heaters, 22 pads, 0 failed wires, as from
  Python).
- Not tried: a GDS written with a PDK other than the generic one;
  whether any tool a user of gdsfactory has writes the SPICE netlist of
  an unrouted layout.
- KLayout's SPICE reader misread an instance line with a quoted
  parameter (`library="Design kits/ebeam"`) in a trial; which netlists
  of other tools are read as they are is not known.
