# 0016: The cases of ELITE are vendored as they are and read by a builder

Date: 2026-12-14. Status: accepted.

## Context

The owner, 2026-12-09, on how to know that the path-length matching
works: "funktioniert können wir ja nach public Problemen in Papern
suchen und Benchmarks erstellen" (search published problems and make
benchmarks), starting with the seven cases of ELITE
(<https://github.com/O-EDA/ELITE>, commit `85183b6`, BSD 3-Clause,
Copyright (c) 2024 Xiaofei Yu). A case is one `path.yml`: pins on a
grid of 10 um with a direction each, a box, obstacles, one matching
group. Design note
[0008](../design/0008-one-reader-for-a-circuit.md), section 3, planned a
converter script that writes a Python module once per case; note
[0010](../design/0010-a-yardstick-for-path-length-matching.md), section
4.1, proposed to keep ELITE's files and read them.

## Alternatives

Put to the owner on 2026-12-14 with the first as the proposal:

- **Converted once into generated modules** (the plan of note 0008).
  Not chosen. The pins would stand a second time, in generated source
  that nothing compares with ELITE's file.
- **Not vendored; the pins retyped by hand.** Not chosen.

## Decision

The owner chose, on 2026-12-14, from the three: "Originaldateien
ablegen", put as "ELITEs YAML-Dateien unverändert mit Lizenztext
ablegen; ein Python-Baustein liest sie, je Fall ein kleines Modul."
(ELITE's YAML files stored unchanged with the licence text; a Python
builder reads them, one small module per case.) The question named the
consequence that BSD-3 files then lie in a repository under the MIT
licence. The choice was made by selecting the option.

## Consequences

- `benchmarks/data/elite/` holds the seven `path.yml`, ELITE's
  `LICENSE` and a line naming the commit. The seven committed
  `final_paths.txt` lie beside them, for the reference line of note
  0010 (section 4.1): that was not part of the question; it is the
  note's design and follows the same rule, unchanged files under
  ELITE's licence.
- Decision [0009](0009-a-circuit-is-read-from-python-or-a-gds.md) is not
  touched: a case is a Python module with `build_schematic()`;
  `path.yml` is not an input format of the router.
- Note 0008, section 3 and slice 5, are replaced in this point by note
  0010; no converter script is written.

Design of note 0010 and not part of the choice: the circuits are called
cases after ELITE, because its absolute target length and its grid are
not taken over (section 4.2 of the note).
