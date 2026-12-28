- A port offset is no longer taken up by a straight run that is shorter
  than the offset against it. Such a run ended pointing backwards, the
  line folded back on itself there, and the verifier refused the layout
  with "crosses its own path" (issue 282). The route now gets its offset
  from another piece, or the net is routed again.
