"""The error of a net without a route.

It has a module of its own so that the hand-off, which ends a net whose
port is blocked before the search, and the dispatch, which ends a net the
search gives up on, raise one class.
"""

from __future__ import annotations


class NoRouteError(RuntimeError):
    """A net finds no route.

    The command line ends such a run with the message and an exit code of
    its own, no traceback (`cli.run_as_program`).
    """
