- The local page draws and removes nets (issue 42, design note 0014, slice
  2): with "Draw nets" on, a press on two ports joins them; "Remove net" or
  the Delete key removes the picked net; "Undo" takes back nets and moves in
  one order. A circuit changed so is saved whole, as `<name>.gds`,
  `<name>.cir` and `<name>.toml`, by the writer of pull request 293, and the
  page says before the save which file it writes ("Save placement as" or
  "Save circuit as"). The server has `POST /api/changes` for it. The button
  "Undo move" is now "Undo".
