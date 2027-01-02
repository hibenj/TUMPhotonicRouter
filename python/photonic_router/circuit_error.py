"""The errors of a circuit: one that cannot be read, and one that says what cannot be."""

from __future__ import annotations


class CircuitError(Exception):
    """What was given as a circuit is not there or is not a circuit.

    The message names the file or the name and what was expected. The
    command line shows it as `error: <message>` and ends with exit code 2
    (design note 0009, section 8). An error inside the code of a circuit,
    such as an import that is missing or an exception in
    `build_schematic()`, is not this error and keeps its traceback.
    """


class CircuitContentError(CircuitError, ValueError):
    """The circuit was read, and what it says cannot be.

    A net at an instance or a port the layout does not have, or a port that
    is an end of two nets. The message names the net and the instance or
    port. As a `CircuitError` it ends the command line with one line and
    exit code 2; it is a `ValueError` too, which these errors were before
    (issue 51).
    """


class CrossingNotInPdkError(CircuitError, RuntimeError):
    """The PDK the circuit activated cannot build the crossing component.

    A run with crossings places `gf.components.crossing()`, built with the
    active PDK, and a PDK that lacks a layer or a cross-section it is
    built from cannot build it. That is a circumstance of the circuit
    (its PDK), not a defect of the router: as a `CircuitError` it ends
    the command line with one line and exit code 2. It is a
    `RuntimeError` too, which this error was before (issue 181).
    """
