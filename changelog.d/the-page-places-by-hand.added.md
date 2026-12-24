- The local page places by hand (issue 42, decision 0026, slice 2 of
  2): with "Move components" on, a component is moved by a drag or by
  the arrow keys in steps of 1 um and its nets follow; "Undo move" takes
  back move after move; "Save as" writes the placement as a placement
  file and loads it, and "Route" routes that file. The loaded circuit is
  never written: a name is saved as `<name>.toml` in the directory the
  server was started in, a path ending in `.toml` where it says. A file
  that is there is written over only at a second press under the same
  name, and only when it is a placement file. The page offers the
  placement files of its directory with the circuits. The instances of a
  GDS are not moved; the page says so.
