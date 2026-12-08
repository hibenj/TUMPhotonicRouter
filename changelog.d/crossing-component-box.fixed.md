- A crossing component without a usable bounding box is an error in the
  realization too. Before, the plan refused it and the realization placed
  it without its size; both read the component and its box in one place
  now.
