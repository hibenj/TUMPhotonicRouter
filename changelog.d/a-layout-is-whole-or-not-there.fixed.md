- A run writes its routed layout into a file beside its place
  (`routed_<name>.unfinished.gds`) and moves it to `routed_<name>.gds`
  when it is whole. A run that is ended while it writes left half a
  file over the layout of the run before; now that layout stays as it
  was.
- `--configuration` with a name that is not known is refused by the
  parser, for the call from Python too: such a name was taken as a
  configuration without flags and the run was routed with the
  defaults.
