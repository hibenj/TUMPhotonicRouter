# 0010: The nets of a GDS are given by a SPICE netlist beside it

Date: 2026-12-10. Status: accepted.

## Context

Decision [0009](0009-a-circuit-is-read-from-python-or-a-gds.md) names a
GDS as a source of a circuit. A GDS without drawn waveguides holds no
nets. On the same day the repository owner said: "Zu einem gds muss man
eigentlich auch Netze definieren in irgendeiner Art. Evtl. sollten wir
dann doch ein file mitnehmen" (a GDS needs its nets defined in some way;
perhaps a file is taken along after all), and later, to the first
proposal (the nets in the circuit's `.toml`, section 9 of design note
[0008](../design/0008-one-reader-for-a-circuit.md)): "welches format
würde am meisten sinn mache und ist verbreitet aus design automation
perspektive. evtl auch für cmos design routing" (which format makes most
sense and is widespread from the view of design automation, perhaps also
of CMOS routing).

## Alternatives

- **The nets in the circuit's `.toml`.** The first proposal. Not chosen:
  a spelling of the router's own, which no other tool writes.
- **LEF/DEF**, the usual input of CMOS routers. Not chosen for this: DEF
  holds the placement itself and so replaces the GDS; it knows turns of
  90 degrees only and needs LEF files for the cells. It may become a
  source of its own later, for a comparison on CMOS routing benchmarks;
  that is not decided.
- **gdsfactory's netlist in YAML.** Not chosen: it repeats the instances
  and placements of the GDS, and gdsfactory builds a circuit from it,
  which is the Python way.
- **A Verilog netlist; EDIF.** Not chosen: a reader of the router's own
  would be needed, and neither is usual in photonics.

## Decision

Proposed to the owner on 2026-12-10: a SPICE netlist (also called CDL)
beside the GDS, the pair that a comparison of layout and schematic (LVS)
uses, and that SiEPIC and Lumerical INTERCONNECT write in photonics. The
owner, asked "SPICE-Netzliste neben dem GDS, ja oder nein?": "ja das
passt so" (yes, that fits).

The nets of a GDS without drawn waveguides are read from a SPICE netlist
beside it.

To the proposal that the GDS written by gdsfactory and not routed (case
A of section 9 of the note) is built first and a GDS of another tool
waits, the owner said: "okay passt" (fine).

## Consequences

- Decision 0009's "no further input format" is narrowed by the owner: a
  netlist beside a GDS is part of the GDS way.
- Section 9 of note 0008 takes the netlist in place of `[nets]` in the
  `.toml`. Where the three tables and the settings of a GDS are written
  is not part of this decision; the note proposes the `.toml`.
- Tried on a netlist of two instances only: the SPICE reader of the
  installed KLayout hands out each net with its instances and pins, and
  turns all names into capitals. How names of the GDS are matched is for
  the slice that builds it.
