- A circuit's `.toml` with a name at its top other than the tables
  `[flags]` and `[config]` (for a GDS also `[kinds]` and `[instances]`)
  ends the run with a message that names the tables the file may hold.
  Such a name was passed over without a word, so a misspelt `[flag]`
  had no effect.
