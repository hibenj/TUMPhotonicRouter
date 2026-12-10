"""The error of a circuit that cannot be read as it was given."""

from __future__ import annotations


class CircuitError(Exception):
    """What was given as a circuit is not there or is not a circuit.

    The message names the file or the name and what was expected. The
    command line shows it as `error: <message>` and ends with exit code 2
    (design note 0009, section 8). An error inside the code of a circuit,
    such as an import that is missing or an exception in
    `build_schematic()`, is not this error and keeps its traceback.
    """
