- The commit hook runs the browser tests of the local page also for a commit
  that stages one of those tests (`tests/test_ui_*_in_a_browser.py`), not
  only for one that stages a file under `python/photonic_router/ui/`: a
  changed browser test was committed with the hook running none.
