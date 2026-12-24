# 0026: A circuit placed by hand is saved as a placement file

Date: 2026-12-24. Status: accepted.

## Context

The local page (issue 42) loads a circuit, draws it and routes it. Its
next step is placing by hand: a user moves an instance and saves the
result as "a file the reader reads". The reader
(`circuits/reader.py`) reads a Python file or a GDS with a SPICE
netlist beside it (decisions
[0009](0009-a-circuit-is-read-from-python-or-a-gds.md) and
[0010](0010-the-nets-of-a-gds-are-a-spice-netlist-beside-it.md)), so
the question was which file the page writes.

Design note
[0012](../design/0012-a-file-for-a-circuit-placed-by-hand.md) measured
the one form that needs nothing new, the GDS with its netlist, on three
circuits (`benes_4x4_flat`, `benes_8x8_flat`, `cascade_12_compact`; one
run each). Every instance, place and net came back and all twelve runs
ended `ok=yes`. What did not come back: the order of the nets (0 of 40,
0 of 128 and 4 of 129 nets at the same place in the order; on
`cascade_12_compact` the routed layout differs, XOR 2,577.3 um² without
path-length matching and 2,771.2 um² with it); a circuit saved a second
time is refused when read; the delay `"auto"` of a Python table has no
spelling in a `.toml`.

## Alternatives

- **A, a GDS with a netlist and a `.toml`.** No new form, and the only
  one that can hold a circuit with instances and nets added. Not chosen
  for moving instances: as measured it is not the loaded circuit with
  the places changed, and each of the three mends is a change of the
  reader of a GDS that users of their own GDS files also meet.
- **B, a placement file.** The circuit stays the file it is; a `.toml`
  names it (`circuit = "..."`) and holds a place for each moved instance
  (`[place.<instance>]`, `x`, `y`). The reader takes it as a third
  source. Nothing of the circuit is written, so none of the losses of A
  can occur. It cannot hold an added instance or net.
- **C, a Python file written by the page.** Not put to the owner: a
  generated file that is then kept by hand, and a module is code the
  page would run.
- **D, places in the `.toml` of the circuit itself.** Not put to the
  owner: saving would write into the files of the loaded circuit, and a
  circuit could have one placement only.

## Decision

The repository owner chose on 2026-12-24, asked "Platzierungsdatei neben
der Schaltung (empfohlen) oder GDS mit Nebendateien?" (a placement file
beside the circuit, recommended, or a GDS with its files beside it):
"Übernimm das empfohlene" (take the recommended one). The recommendation
was answer 1 of section 7 of the note: B now, A when instances and nets
are added.

A circuit placed by hand is saved as a placement file. The page never
writes over the loaded circuit.

## Consequences

- `find_circuit` gets a third source: a `.toml` that holds `circuit`.
  The reader owns the form and its refusals; the page writes the file
  through one function of `circuits/`. This is a new way into the flow
  and is built as section 10 of the note says: the reader first, the
  page second.
- The name of a placement file is the name of its circuit in a run, so
  its layout does not write over the one of the circuit it names.
- No pin moves: no pinned circuit is a placement file, and a run without
  one is not touched.
- Adding or removing an instance and drawing a net on the page are not
  decided here. They need a whole circuit in a file; A is the candidate.
  Its place is issue 42, and it starts with a design note of its own and
  the three mends of the reader of a GDS: the order of the nets (issue
  268), a second save (issue 269) and a spelling for `"auto"` (issue
  270). The places of B apply to a circuit of either form, so nothing
  built for B is taken back then.
- The routed difference on `cascade_12_compact` carries the reasoning
  against A only and was measured once; it is checked again when A
  comes back.
