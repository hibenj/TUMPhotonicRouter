# 0008: One reader for a circuit

Status: **proposal of 2026-12-09, not agreed.** Written from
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
modules and read from the returned table by tests only.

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
- A circuit can be given as a file, without a Python module: a netlist
  file, or a layout with its extraction configuration (goal 5: a new
  circuit is one file and no code).
- A wrong input ends the run with the file, the line or the key, and what
  was expected (goal 1: the run says that it has no result).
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
| A name (`benes_16x16_flat`, `private.x`) | The module of that name, as today, with its `.toml` |
| A path ending in `.yml` | A netlist file (below) |
| A path ending in `.gds`, with `--extraction <file>` | Extraction and rebuild, in memory |

The reader works in two steps, because the run needs the two halves at
different times: the flags and settings before the command line is
parsed (they are its defaults), the schematic after. `find_circuit`
resolves the source and reads the flags and settings without building
anything; its result builds the `Circuit` when the flow asks. A wrong
command line therefore does not first build a circuit of 20,000 nets.

`flow.load_benchmark`, `load_benchmark_metadata` and the reading of the
`.toml` become calls into the reader; the flow receives the `Circuit` and
passes it on, and no later stage imports a module by name.

**The netlist file.** The format of the ten files that exist
(`instances`, `schematic_placements`, `nets`; close to the netlist of
gdsfactory, whose keys are `instances`, `placements` and `nets` or
`routes`), with one added top-level key `router` that carries the
matching tables and the flags and settings of the `.toml`. A file
without that key routes with the defaults. Whether the reader also takes
the key names of gdsfactory itself is left to slice 3. The reader takes
the three keys and `router`; it reads the tuple tag as a list and
nothing else that the full loader would build. The eight further keys
found in the ten files (the six of the nine, and `source` and `design`
of the tenth) are named in a list of keys that are skipped; a key that
is in neither list is an error. Unknown keys under
`router` are an error. The YAML is read with a loader that keeps line
numbers, and every error names file and line.

**A layout.** The extraction and the rebuild stay as they are; the
reader calls them and takes the `Schematic` instead of writing a module.
The extraction configuration becomes a file (TOML) with the rules that
are a Python table today; it stays outside the repository for the
private circuits. `extract_private_benchmark.py` keeps writing modules
until the private circuits have been moved (section 8).

**ELITE.** A case of ELITE (`path.yml`) is not a layout: it gives pins
on a grid of 10 um with a direction each, a bounding box, obstacles,
matching groups and a target length. A converter
(`scripts/convert_elite_case.py`) writes a netlist file in which each pin
is a one-port component at its place. It is a script and not a way of
the reader, because it is used once per case.

## 4. Alternatives considered

- **Keep the modules as the only way in and generate one per file.** It
  is today's state. Rejected for the second goal of section 2: a circuit from
  a file stays generated source code, and an interface would have to write
  Python.
- **A format of its own (TOML or JSON).** One more format to describe and
  to convert the ten netlist files into. The netlist with these keys
  exists and is what LiDAR publishes its circuits in; only the `router`
  key is new.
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
they are; the full check holds all routed results. From slice 2 on a new
way in exists beside the old; for the ten LiDAR circuits both ways are
compared in a test (same instances, placements, nets), and the pinned
cells keep running by name.

## 6. Checks

- A test that `read_circuit(name)` gives, for every module under
  `benchmarks/`, the schematic and the tables that the three places give
  today (slice 1; removed with the old functions).
- A test per kind of wrong input (unknown key under `router`, a net to a
  port that does not exist, a placement without an instance, a missing
  file) that the error names file and line.
- The ten LiDAR circuits read from the file and through their module
  give the same circuit.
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
3. The netlist file with the `router` key and its errors; the ten LiDAR
   modules read through it. Needs the first decision of section 8.
4. The ELITE converter and the seven cases as netlist files (start of
   issue 40). Needs the first decision as well.
5. A layout as a source: the extraction configuration as a file, the
   reader's third way. Needs the second decision; if the private
   circuits stay generated modules, `extract_private_benchmark.py` stays
   the one way for them and this slice is not cut.
6. `ARCHITECTURE.md` and `docs/CONFIGURATION.md`: how a circuit is given.

## 8. Open

For the owner:

- Whether the netlist of the ten files with a `router` key is the
  described format (section 3), or one of the alternatives of section 4.
- Whether the private circuits move to the third way (layout and
  configuration file, nothing generated) or stay generated modules.
- How ports are to be found in a GDS that today's rules do not read (pin
  layers, labels, a port table). No such layout is at hand; the question
  is left until one is.

Not known:

- Whether a loader that keeps line numbers reads the ten files as the
  full loader does once the tuple tag (in five of them) is taken as a
  list (slice 3 shows
  it by the comparison of section 6).
- Whether every table of the matching can be written in YAML without
  loss; `INTERNAL_DELAYS_UM` holds a value that stands for "computed"
  (`is_auto_internal_delay_value`), which needs a spelling in the file.
- Whether the cases of ELITE convert without loss: their pins lie on a
  10 um grid with a "terminal access" rule of their own, and their
  lengths are counted in grid steps.
