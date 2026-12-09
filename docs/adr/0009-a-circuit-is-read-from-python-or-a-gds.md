# 0009: A circuit is read from Python with gdsfactory or from a GDS

Date: 2026-12-10. Status: accepted.

## Context

Design note [0008](../design/0008-one-reader-for-a-circuit.md) (proposal
of 2026-12-09) asked which forms of input the router reads. It proposed
three: the name of a Python module that builds a gdsfactory `Schematic`
(today's way), a netlist file in YAML with an added key of the router's
own, and a layout (GDS) with a configuration for the extraction. Its
section 8 left the format to the repository owner.

## Alternatives

- **A netlist file as a third source**, as the note proposed. Not chosen:
  it is not a form users normally have.
- **A format of the router's own** (TOML or JSON). Not chosen for the
  same reason.

## Decision

The repository owner, 2026-12-10, in answer to the note: "ich würde sagen
einlesen entweder von den Python gdsfactory Sachen oder gds. das ist ja
was normalerweise verwendet wird von Anwendern" (reading in either from
the Python gdsfactory things or from GDS; that is what users normally
use).

A circuit is read from Python with gdsfactory or from a GDS. No further
input format is added.

## Consequences

- Note 0008 drops the netlist file as a source. The ten netlist files
  under `benchmarks/data/` stay data that their Python modules read.
- The decision does not say where the nets of a GDS without drawn
  waveguides come from, how ports are found in a GDS that today's
  extraction does not read, or whether a Python file outside
  `benchmarks/` is named by its path. These stay open in section 8 of
  the note; the note's reading of "Python with gdsfactory" as "a module
  with `build_schematic()`" is the note's and not part of this record.
