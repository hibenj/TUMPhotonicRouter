- The routed GDS of a circuit read from a GDS (`build/routed_<name>.gds`)
  is now that file with the routes added: its cells stand in the result
  as they were given, with their names, their inner structure and their
  texts, and the top cell keeps its name. Before, the result held a flat
  copy of each cell. What is drawn is the same on every layer.
