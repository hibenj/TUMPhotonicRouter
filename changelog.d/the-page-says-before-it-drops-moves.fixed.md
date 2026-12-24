- Placing by hand on the local page, after a review of the page and its
  server (issue 42). Loading a circuit over moves that are not saved is
  said first, and a second press loads. Nothing moves while a placement
  is being saved or a circuit loaded, and a drag under way is taken
  back; before, such a move was lost without a word. A component moved
  back to its place with the keys leaves nothing to save, and "Route" is
  on again. A whole number too large for a place (`x = 1` with 400
  zeros), in a placement file or in a request of the page, is refused
  with a message; before, it ended in a traceback. Writing a placement
  file no longer sets the mask of the process for a moment; the file
  being written is `.<name>.toml.<random>.unfinished`, which is offered
  nowhere when a killed server leaves it. A name with a null character
  is refused as no circuit and no file.
