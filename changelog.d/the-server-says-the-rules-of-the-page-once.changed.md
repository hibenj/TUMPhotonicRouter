- The local page holds no rule of its own for a change any more. The pattern
  of a name and the four sentences it says before a save (a name that is no
  name, an instance that is there, a port that has a net, a port the router
  does not join) are sent by the server with every loaded circuit, and the
  server refuses with the same sentences (`ui/rules.py`). A net at a port the
  router does not join is refused by the server before anything is written.
  A kind of the PDK that a saved circuit does not keep ("ring_single_pn") is
  refused when it is added, not when the circuit is saved. The commit hook
  runs the browser tests of the page (`scripts/check_page.sh`, about 40 s)
  for a commit that stages a file under `python/photonic_router/ui/`; without
  a browser that check fails and says so (issue 42).
