- A circuit that cannot be read as it was given (no such name or file,
  no `build_schematic()`, a table under a misspelt name, a `.toml` that
  is not TOML) ends the run with one line `error: <message>` and exit
  code 2 instead of a traceback. In Python it is one error,
  `photonic_router.circuits.CircuitError`, where it was
  `FileNotFoundError`, `ModuleNotFoundError`, `ImportError`,
  `AttributeError`, `TypeError` or `ValueError` before. An error inside
  the code of a circuit keeps its kind and its traceback.
