# 0008: One reader for a circuit

Status: **proposal of 2026-12-09; the sources of a circuit decided by
the repository owner on 2026-12-10**, decision
[0009](../adr/0009-a-circuit-is-read-from-python-or-a-gds.md) (section 3:
Python with gdsfactory, or a GDS; no further input format). The rest is not agreed.
Built: slice 1 (pull request 140), slice 2 (141, and the four tables
that only tests read: their reading moved to `tests/fixtures/`) and
slice 3 (142). Section 9, added on 2026-12-10, is about the GDS way: its netlist and
its first case are decided (decision 0010). How a GDS is read is worked
out in note [0009](0009-reading-a-gds.md), which takes over slice 4 and
replaces what section 9 proposes for the tables of a GDS. The ELITE
converter of section 3 and slice 5 are replaced by decision
[0016](../adr/0016-the-elite-cases-are-vendored-as-they-are.md) and
note [0010](0010-a-yardstick-for-path-length-matching.md), section 4:
ELITE's files are vendored unchanged and read by a builder.
Written from
[issue 41](https://github.com/hibenj/TUMPhotonicRouter/issues/41); row 2
of stage B in note
[0006](0006-inventory-and-rework-proposals.md), section 5. Section 8
lists what the owner has to decide before a slice after the first is cut.
Nothing of the design is built.

## 1. Context

A circuit reaches the router as a Python module `benchmarks/<name>.py`
with a function `build_schematic()` that returns a gdsfactory `Schematic`
(instances, placements, nets). What belongs to one circuit is read in
three places, each of which finds the module by its name again:

| What | Where it is read | From |
|---|---|---|
| Instances, placements, nets | `flow.load_benchmark` | `build_schematic()` |
| Tables of the path-length matching (`NODE_TYPES`, `INTERNAL_DELAYS_UM`, `INPUT_PORTS_BY_COMPONENT` and four more) | `benchmark_metadata.load_benchmark_metadata` | module attributes, by `getattr` with an empty default |
| Flags and settings of the run | `cli._benchmark_defaults_path` and the lines after it | `benchmarks/<name>.toml` |

A table whose name is misspelt in a module is read as empty, and no check
says so. Of the seven tables the flow passes three to the router
(`CircuitMetadata` in `routing/options.py`: node types, internal delays,
input ports by component). The other four (`TOPOLOGY_METADATA`,
`NODE_DEPTHS`, `NODE_RANKS`, `EDGE_RANKS`) are declared by the 13 Benes
modules and read from the returned table by tests only. (Since slice 2
the tests read them through `tests/fixtures/benchmark_tables.py`, and
the router's module knows three names.)

Behind the module there are already three sources of a circuit:

- **Written by hand or generated in Python**: Benes, the cascades, the
  heater cells (the generators `benchmarks/benes.py`, `cascade.py`).
- **A netlist file**: the ten files under `benchmarks/data/` are
  netlists in YAML taken from the LiDAR repository. All have the
  top-level keys `instances`, `schematic_placements` and `nets`. Nine
  have six more (`schema`, `ports`, `schema_version`, `settings`,
  `library`, `constraints`), and five of the nine hold values tagged
  `!!python/tuple`; the tenth (`multiportmmi_8x8.yml`) has `source` and
  `design` instead and no tag. All are read with the full loader of
  PyYAML;
  `benchmarks/multiportmmi_yaml.py` (139 lines) turns one into a
  `Schematic`, and each circuit has a module of a few lines that names its
  file.
- **A layout**: `gds/gds_circuit_extraction.py` (1,253 lines) reads
  components, ports and nets from a hierarchical GDS,
  `gds/gds_circuit_rebuild.py` (677 lines) rebuilds them with generic
  components, and `scripts/extract_private_benchmark.py` writes the result
  as a Python module. Its configuration (which cell is which component)
  is a Python table outside the repository.

So a file can be routed today only after a Python module was written for
it, a circuit from a layout is generated source code, and an error in an
input file is a Python traceback.

## 2. Goals and non-goals

Goals:

- One record that holds everything read for one circuit, and one function
  that builds it; the three places above read the record
  (`PURPOSE.md` goal 5).
- A circuit is given in one of the two forms that users of gdsfactory
  have: Python that builds it, or a GDS (goal 5: a new circuit needs no
  change to the router and no generated source code).
- A wrong input ends the run with the file, the name or the key that is
  wrong, and what was expected (goal 1: the run says that it has no result).
- The seven cases of ELITE can be read, for the comparison of issue 40
  (goal 3: the quality of the matching is measured on cases that others
  published).

Non-goals:

- No change to what is routed: every circuit of the repository gives the
  same `Schematic` and the same tables as today (`PURPOSE.md` goal 2).
- No new extraction. Reading a foreign GDS whose ports are not found by
  today's rules (short edges of the waveguide polygons that touch a
  component) is not part of this note; see section 8.
- No graphical interface. The record is what a later one would show.
- The Python modules are not removed.

## 3. Design

**The record.** `Circuit` (frozen), in a new module
`python/photonic_router/circuits/`: the name, the `Schematic`, the
three tables the router reads (today's `CircuitMetadata`), the flags and
settings of the run, and the path each part was read from, which the
errors of section 6 and the record of a run name. The four
tables that only tests read are not taken into the record; what happens
to them is slice 2.

**The reader.** `read_circuit(source)` returns a `Circuit`. The source
decides the way, and there is one way per kind of source:

| Source | Way |
|---|---|
| A name (`benes_16x16_flat`, `private.x`) | The module of that name under `benchmarks/`, as today, with its `.toml` |
| A path ending in `.py` | A Python file anywhere with `build_schematic()`, with a `.toml` beside it if there is one |
| A path ending in `.gds`, with `--extraction <file>` | Extraction and rebuild, in memory |

The first two are one way, Python with gdsfactory: the name is a short
form for a file under `benchmarks/`. The decision of 2026-12-10 names
these two forms because they are what users of gdsfactory normally
have; a file format of the router's own is not added.

The reader works in two steps, because the run needs the two halves at
different times: the flags and settings before the command line is
parsed (they are its defaults), the schematic after. `find_circuit`
resolves the source and reads the flags and settings without building
anything; its result builds the `Circuit` when the flow asks. A wrong
command line therefore does not first build a circuit of 20,000 nets.

`flow.load_benchmark`, `load_benchmark_metadata` and the reading of the
`.toml` become calls into the reader; the flow receives the `Circuit` and
passes it on, and no later stage imports a module by name.

**The ten netlist files** under `benchmarks/data/` stay what they are:
data that the modules of the ten circuits read through
`benchmarks/multiportmmi_yaml.py`. They are not a way into the router.

**A layout.** The nets of a GDS are decided since (a SPICE netlist
beside it, decision 0010, section 9). For the configuration and the
tables of a GDS, section 9 proposes the circuit's own `.toml` in place
of what this paragraph proposes; neither is agreed. The extraction and the rebuild stay as they are; the
reader calls them and takes the `Schematic` instead of writing a module.
The extraction configuration becomes a file (TOML) with the rules that
are a Python table today; it stays outside the repository for the
private circuits. `extract_private_benchmark.py` keeps writing modules
until the private circuits have been moved (section 8).

**ELITE.** A case of ELITE (`path.yml`) is not a layout: it gives pins
on a grid of 10 um with a direction each, a bounding box, obstacles,
matching groups and a target length. A converter
(`scripts/convert_elite_case.py`) writes a Python module in which each
pin is a one-port component at its place. It is a script and not a way of
the reader, because it is used once per case.

## 4. Alternatives considered

- **Keep the modules as the only way in and generate one per file.** It
  is today's state. Rejected for the second goal of section 2: a circuit from
  a file stays generated source code, and an interface would have to write
  Python.
- **A netlist file as a third source** (the YAML of the ten LiDAR files
  with an added key for the matching tables and the settings; the first
  version of this note proposed it). Not taken, by the decision of
  2026-12-10: users have Python or a GDS, and a third form would have to
  be described, checked and kept.
- **Nets and matching groups as labels in the GDS.** One file instead of
  two, but it cannot be read or changed without a layout tool, and the
  private layouts would have to be edited. Not taken as the first way;
  it can be added as a further source later without touching the record.
- **Convert every module to a file once and delete the modules.** The
  generators are parametric (`benes(n)`); files for 128x128 would be
  large, and the generator is the shorter description. The modules stay
  as the way for generated circuits.

## 5. Effect on the pins

None is intended. Slice 1 changes where the parts are read and not what
they are; the full check holds all routed results. The pinned cells keep
running by name. A layout as a source is compared in a test with the
module that the extraction script writes from the same layout (same
instances, placements, nets).

## 6. Checks

- A test that `read_circuit(name)` gives, for every module under
  `benchmarks/`, the schematic and the tables that the three places give
  today (slice 1; removed with the old functions).
- A test per kind of wrong input (a file that does not exist, a Python
  file without `build_schematic()`, a function that returns something
  else, a misspelt table name, an unknown key in the extraction
  configuration) that the error names the file and what was expected.
- The logic harness gets a statement: no module outside
  `photonic_router/circuits/` imports from `benchmarks`.

## 7. Slices

1. The record and the reader for a name; the three places call it.
   Behaviour unchanged.
2. A misspelt table name in a module is an error (the tables are read by
   a list of known names; an unknown upper-case name that looks like a
   table is refused). The four tables that only tests read: the tests
   read them from the generator directly, or the tables are removed where
   no test needs them.
3. A path to a Python file as a source.
4. A layout as a source, by the cases of section 9: first a GDS
   written by gdsfactory with its nets in a SPICE netlist beside it
   (decision 0010); then the extraction configuration of a routed layout as a
   file.
5. The ELITE converter and the seven cases as modules (start of
   issue 40).
6. `ARCHITECTURE.md` and `docs/CONFIGURATION.md`: how a circuit is given.

## 8. Open

For the owner:

- How ports are to be found in a GDS that today's rules do not read (pin
  layers, labels, a port table). No such layout is at hand; the question
  is left until one is.
- Whether the private circuits move to the GDS way once slice 4 exists
  or stay generated modules; until then `extract_private_benchmark.py`
  stays the one way for them.
- Where the extraction configuration of a routed GDS is written:
  section 3 proposed a file of its own, section 9 the circuit's `.toml`.
  (For a GDS that is not routed, the matching tables are derived and
  what is not known is written per kind in the `.toml`: note 0009,
  section 5.)

Not known:

- Whether the cases of ELITE convert without loss: their pins lie on a
  10 um grid with a "terminal access" rule of their own, and their
  lengths are counted in grid steps.

## 9. A GDS as a source: three cases (proposal of 2026-12-10)

Decided by the owner on 2026-12-10, decision
[0010](../adr/0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md):
the nets are read from a SPICE netlist beside the GDS, and case A is
built first. The rest of this section is not agreed. After decision 0009 the owner said on the same day that a
GDS needs its nets defined in some way and that a file beside it is
possible again; the ideas were to be looked at first. This section is
that look. The measurements are in a comment on
[issue 41](https://github.com/hibenj/TUMPhotonicRouter/issues/41#issuecomment-7571648556)
and its correction below it; they were made on one circuit
(`heater_s_mod`, 63 instances, 81 nets) and are a first reading.

What a GDS holds depends on who wrote it:

| The GDS | Components and places | Ports | Nets |
|---|---|---|---|
| A. Written by gdsfactory, not routed | in the file | in the file (gdsfactory's own information) | not in the file |
| B. Written by another tool, not routed | in the file | not in the file | not in the file |
| C. Routed already (today's extraction) | in the file | read from the ends of the drawn waveguides | read from the drawn waveguides |

**The nets (decided).** A SPICE netlist beside the GDS: one line per
instance with the net of each of its ports, and one `.subckt` line per
cell that gives the order of the ports. The first proposal here was a
table `[nets]` in the `.toml`; decision 0010 holds why it was dropped.

**Proposal for the rest.** The `.toml` that every circuit already has
for its flags and settings carries what the netlist does not:

- The three tables a Python file declares as attributes. This note
  proposed them as `[tables.node_types]`, `[tables.internal_delays_um]`
  and `[tables.input_ports_by_component]`; note
  [0009](0009-reading-a-gds.md), section 5, replaces that: the tables
  are derived, and what is not known is written per kind.
- For case B only, `[ports]`: per cell, its ports with place, direction
  and width; or `[ports] pin_layer = [1, 10]` when the cells carry pin
  marks, which the reader then reads with KLayout.

Case A is built first (decided): it needs only the netlist, and it is
what a user of gdsfactory has after placing. Case C stays what it is, with its
configuration moved from a Python table to the same `.toml`. Case B
waits for a layout that needs it.

Why this and not the others:

- **Other forms of a netlist** (LEF/DEF, gdsfactory's YAML, Verilog,
  EDIF): in decision 0010.
- **Nets as labels in the GDS.** One file, but not readable or
  changeable without a layout tool.
- **Pins by gdsfactory's own reader.** `add_ports_from_siepic_pins` of
  the installed version (9.51.0) fails on a file it wrote itself; the
  marks would be read with KLayout, as the extraction reads shapes.

Not known (note 0009 takes these up): how the names of the netlist are matched to those of the GDS
(the SPICE reader of the installed KLayout turns names into capitals,
tried on a netlist of two instances); whether instance names survive in a GDS from every writer
(they did here); a hierarchical GDS; a GDS of a foundry PDK.
