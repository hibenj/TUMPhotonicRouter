- `python -m photonic_router ui [circuit] [--port N]` serves one local
  page on 127.0.0.1 that shows a circuit as it is placed (issue 42): the
  components as their outline with their ports, each net as a line from
  port to port, the lists of instances and nets, the warnings of the
  reader; move and zoom with the mouse or the keyboard, pick a
  component or a net with a click. The page draws the circuit itself
  from data the server sends once (`photonic_router.ui.circuit_data`).
  It needs the new optional extra `ui` (`starlette`, `uvicorn`); a
  request needs the token of the session and 127.0.0.1 or localhost as
  its host. The page does not route yet.
