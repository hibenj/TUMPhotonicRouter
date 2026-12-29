- The type check passes with the stubs of shapely released on 2026-12-29:
  `StubShape.stub_piece` says that the widened stub is one polygon before it
  reads its outline, and refuses a stub that widens into several pieces.
