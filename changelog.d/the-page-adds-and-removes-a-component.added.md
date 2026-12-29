- The local page adds and removes components (issue 42, design note 0014,
  slice 3). "Add" puts one more component of a kind the loaded circuit has
  at the middle of the view, as a copy of an instance of that kind: the same
  component and settings, and what the circuit says of that instance for the
  path-length analysis. Its name is proposed (`<kind>_<n>`) and can be typed
  over. "Remove component" (Delete) removes the picked component with the
  nets that end at it, as one step that "Undo" takes back; the button says
  how many nets go with it, and the nets that stay keep their order. Such a
  circuit is saved whole, like one with a net drawn or removed.
