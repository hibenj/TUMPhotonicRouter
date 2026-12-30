- The local page adds a component of a kind the loaded circuit does not have
  (issue 42, design note 0014, slice 5): the list beside "Add" also holds
  the kinds of the generic PDK, each with the settings the PDK gives it. A
  kind is offered when it is built without a setting of the user's and has
  at least one port the router joins (an optical port of the router's width
  on its layer); the line under the list says how many kinds are left out
  and why. The first use of the list builds every kind once in the server,
  which takes some seconds, and the page says that it waits. No circuit is
  refused that was read before: a net at another port is refused when the
  circuit is saved, as before.
