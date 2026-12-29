"""The syntax tree of a source file, parsed once for the session.

Four tests walk the trees of the whole package (the architecture invariants, the fallback
register twice, the removed modules); parsing it takes 0.4 s each time. The trees are
handed out shared: a test reads them and changes nothing.
"""

from __future__ import annotations

import ast
import functools
from pathlib import Path


@functools.cache
def tree_of(path: Path) -> ast.Module:
    return ast.parse(path.read_text(encoding="utf-8"))
