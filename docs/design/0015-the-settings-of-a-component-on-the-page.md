# 0015: The settings of a component on the page

Status: **proposal of 2026-12-30. Nothing of it is built.** Written
from issue 42 and from section 7 of note
[0014](0014-a-circuit-with-instances-and-nets-added-by-hand.md), which
left the settings of a component for later. Section 8 holds what the
owner is asked to choose.

## 1. Context

On the local page a component is added as a copy of one the loaded
circuit has, with that one's settings, or as a kind of the PDK with the
settings the PDK gives (note 0014, slices 3 and 5). Nothing changes a
setting: a straight is as long as the one it was copied from, or 10 um.
A circuit made by hand is therefore a variant of a loaded one.

Measured on 2026-12-30, on `main` with pull requests 305 and 306, with
the gdsfactory of that day:

- **What settings there are.** The 147 kinds the page offers have
  1,520 settings between them, by the signatures of their functions.
  By the type of the default: 611 numbers, 113 booleans, 468 texts (119
  of them `cross_section`; most others name another component or a
  port), 230 with the default None, 53 sequences, 37 functions, 7
  paths, 1 mapping. Of the 230 with None, 115 are a number or None by
  their annotation (`float | None`: the `radius` of a bend, the `width`
  of a straight), 48 a component, 27 a cross-section, 18 a layer. 134
  of the 147 kinds have at least one number or boolean; the median kind
  has 4, the largest 18.
- **A setting changes the ports.** `straight`: `length` 20 to 35 moves
  `o2` from x = 20 to x = 35. `taper`: `width2 = 3` makes `o2` 3 um
  wide, which the router does not join; `with_two_ports = False` takes
  `o2` away.
- **A wrong value.** gdsfactory raises whatever the function raises:
  `length = -5` a ValueError ("length = -5 needs to be > 0"),
  `length = "abc"` a TypeError about `<`, `npoints = 0` an IndexError,
  a setting the function does not have a TypeError, a cross-section
  that is none a ValueError that lists the ones there are.
- **A saved circuit holds its settings, in the GDS.** A circuit of
  `straight` with `length = 20`, `mmi2x2` with `width_mmi = 6` and
  `taper` with `width2 = 3`, saved whole: kfactory writes with every
  cell the function that built it and all its settings, the defaults
  too, as meta information of the cell (`kfactory:function_name`,
  `kfactory:settings`; read raw with klayout, and with kfactory as
  `cell.settings`). The reader of a GDS keeps both with the copy of
  the cell it registers (`gds_source.kind_of`, `_settings_of`, which
  the rule for an internal delay reads already). What is empty is the
  schematic: the instance names the registered cell
  (`straight_gds_<key>_<key>`) and has no settings of its own. Built
  again from the kept function and settings, each of the three cells
  has the box and the ports of the cell of the file.

  A first version of this note said the settings are lost by a save.
  It had looked at the schematic and at `cell.settings` of the copy,
  and not at what the reader keeps.

So what is known for an instance of a Python circuit is known for one
of a saved circuit too, in another place; the design has to read both
and needs no new place.

## 2. Goals and non-goals

- A user picks a component on the page, sees its settings, changes one,
  sees the component as it then is, saves, and routes what was saved.
- A value the function does not take is said at once, with the name of
  the setting, and changes nothing.
- A change of a setting never removes or moves a net without saying
  so.
- What the page draws for a changed setting is what a save writes: one
  way to build a cell, the one of `records.layout_from_schematic`
  (as for the kinds of the PDK, `pdk_kinds._built`).
- Non-goals: a setting that is not a number or a boolean (a
  cross-section, another component, a layer, a function); a PDK other
  than the generic one (issue 181); a setting of a cell of a GDS that
  this router did not write; changing which kind an instance is of.

## 3. Design

### 3.1 Which settings are shown

Those of the function of the kind whose default is a number or a
boolean: 724 of the 1,520. Each is shown by its name, with the value
the instance has, in a field for a number or a box to tick. The
others are not shown, and one line under the fields says how many are
not ("5 more settings are not numbers and stay as they are").

A setting whose default is None and whose annotation is a number or
None (115) is shown in a second slice as a field that may stay empty,
which means "as the PDK gives it". It is held back because the type
comes from the annotation and not from a value, which is a second rule
to read a signature by.

`cross_section` is not shown although it is the most frequent setting:
another cross-section changes the width and the layer of the ports,
and the router joins one width on one layer.

### 3.2 What the page does

With a component picked, the side of the page shows its settings under
its name. "Apply" asks the server for the kind as it is with the
changed settings (`GET /api/kind` with the settings beside the name;
the server builds it as a save would and answers with box, outline and
ports as for any kind); the page draws the instance with it. The change
goes into the list of changes like a move, undo takes it back, and
"Route" stays off until it is saved. At the save the page sends the
settings of every instance it changed; the server puts them into the
schematic (`ui/changes.py`, a step between "added" and "drawn nets")
and the writer writes the cells that result.

### 3.3 A wrong value

Checked in two steps, both by the server. First the type: a field for
a number holds a number that is finite, a box a boolean; otherwise
"'length' of 'straight_1' takes a number, and 'abc' is none". Then the
build: whatever the function raises is caught, as `pdk_kinds` catches
it for a kind that does not build, and said as "'straight_1' cannot be
built with length = -5: length = -5 needs to be > 0". The catch stands
around the one call that builds the cell and around nothing of the
router's own code, so that it hides no fault of ours. The words after
the colon are the library's, and for some values they say little
(`npoints = 0`: "index 0 is out of bounds for axis 0 with size 0");
the sentence before the colon always names the instance, the setting
and the value. The component stays as it was.

A kind that is built and is then no kind the page offers (no port the
router joins, drawn at any angle, a cell that names no function) is
refused with the sentence of `pdk_kinds` for it.

### 3.4 The nets of a component whose ports change

Three cases, by what the build gives for a port that is an end of a
net:

- **It moved.** The net stays: its end is a name, and the page draws
  it to where the port is now.
- **It is gone, or the router does not join it any more.** Recommended:
  the change is refused, and the sentence names the port and the net
  ("with with_two_ports = False 'taper_1' has no port 'o2', at which
  the net 'net_3' ends: remove the net first"). A setting is typed, and
  a slip of the finger should not take nets away. The other way: the
  nets go with the change, as one step that undo takes back, as when a
  component is removed (note 0014, section 8, question 4).

### 3.5 Which instances have settings to change

- An instance of a Python circuit, and one added on the page: the
  schematic names its function and its settings.
- An instance of a circuit that was saved whole, and of any GDS that
  gdsfactory wrote: the cell names its function and its settings
  (section 1).
- An instance whose cell names no function (a cell drawn by hand, a
  GDS of another tool): nothing is known, and the page says "the
  settings of this cell are not known".

Recommended: one function gives, for an instance, the function and
the settings it was built with, from the schematic where it has them
and from the cell otherwise; the page shows the settings of every
instance for which it gives a function of the PDK. A change builds the
instance anew from function and settings, and in a circuit read from a
GDS puts it in place of the cell of the file. No file gains a key: the
GDS a save writes holds the settings already, and there is no second
place that could say something else.

Two things this has to hold, both checked when the change is applied
and not when the circuit is read (reading builds nothing):

- The kept settings are all of them, texts and None included
  (`straight = "straight"`, `width = None`). The instance is built
  from all of them with the changed ones over them; only numbers and
  booleans can be changed (section 3.1).
- The cell of the file need not be what function and settings build
  today (another version of gdsfactory, a cell changed after it was
  built). Before a setting of such an instance is changed, the cell is
  built with its kept settings unchanged and compared with the cell of
  the file by box and ports; if they differ the change is refused
  ("'a' is not what straight builds with the settings its cell names:
  it is not changed"), and the instance stays the cell of the file.

The other way: settings are changed only where the schematic names
them (a Python circuit, a component added since the circuit was
loaded), and not after "save, close, open". Smaller by the comparison;
a user who saved and came back finds the fields gone, although the
file holds what they would show.

### 3.6 A copy, and the tables

A copy takes the settings of the instance it copies, as today, and
they can be changed afterwards like any others. It also takes that
instance's entries in the tables of the path-length analysis (note
0014, section 3.3). An internal delay given as a number is then that
of the copied instance whatever the length becomes. Recommended: a
change of a setting keeps the entries and the page says, once, that
the internal delay of the instance is a number the circuit gives and
was not changed. What a table that says `"auto"` gives for such a
component is issue 291.

## 4. Alternatives considered

- **All settings as text** (one field that takes TOML or JSON). Shows
  everything, and moves the question of what a cross-section or a
  component may be onto the user. Not taken: 468 of the settings are
  texts, 119 of them a cross-section, and a cross-section changes the
  one width the router joins.
- **Only the length of a straight.** The one setting most circuits
  need. Not taken as the design, because the rule "numbers and
  booleans of the signature" costs the same code and covers 134 kinds;
  it is the first test.
- **A new kind for every changed setting**, offered in the list like a
  kind of the PDK. Keeps "a kind has its settings" and needs no fields
  beside an instance; changing a length then means remove, add and
  wire again.
- **The settings a second time, in the `.toml`** (two keys of the
  instance, `function` and `settings`). Readable and changeable by
  hand. Not taken: the GDS holds them already (section 1), and a
  second place can say something the file does not show; it would
  need a check of its own at every reading.

## 5. Effect on the pins

None. Nothing a run of a benchmark reads changes, and no file gains
a key.

## 6. Checks

Besides the tests of each slice, once per slice and reported with it:
every shown setting of every offered kind is given its own default
again and must build the cell the kind has (a setting that is shown
and cannot be set is found by that); and for `straight`, `mmi2x2`,
`bend_euler`, `taper` and `mzi2x2_2x2` one changed number each, saved,
read and routed.

## 7. Slices

1. **Numbers and booleans of an instance whose settings the schematic
   names** (a Python circuit, a component added on the page): the
   fields, "Apply", the two checks of a value, the nets by the choice
   of section 3.4, undo, save. The server side first, then the page.
2. **An instance of a circuit read from a GDS** shows and changes the
   settings its cell names (section 3.5), with the comparison before
   a change, if that way is chosen.
3. **Settings with the default None that are a number by their
   annotation** (section 3.1).

Left for later, each with its place in issue 42: a cross-section, a
component or a layer as a setting; a PDK of the user's (issue 181);
what a copy takes of the tables (issue 42, comment of 2026-12-30).

## 8. For the owner to choose

Each has a recommendation. Nothing is built before an answer.

1. **Which settings are shown** (section 3.1). Recommended: numbers
   and booleans, by the signature of the function; the rest stay as
   they are and the page says how many. The other ways: every setting
   as text, or the length of a straight alone.
2. **A net at a port that a setting takes away** (section 3.4).
   Recommended: the change is refused and names the net. The other
   way: the net goes with the change, as one step that undo takes
   back.
3. **Whether the settings of a saved circuit can be changed**
   (section 3.5). The GDS a save writes holds them already.
   Recommended: yes, read from the cell, with a comparison before a
   change that the cell is what its settings build; no file gains a
   key. The other way: no; settings are changed before the first save
   only.
4. **Whether `cross_section` is ever a setting on the page** (section
   3.1). Recommended: not while the router joins one width on one
   layer; it comes with a PDK of the user's (issue 181).
