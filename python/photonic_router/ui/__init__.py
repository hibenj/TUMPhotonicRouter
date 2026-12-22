"""The thin graphical interface: one local page (issue 42).

`python -m photonic_router ui [circuit]` starts a small server on
127.0.0.1 and prints the address of the page. The page shows the circuit
that was read as it is placed, and draws it itself: the server sends the
circuit as data (`circuit_data.circuit_data`: the kinds of component
with outline and ports, the instances with their place, the nets), and
panning, zooming and picking happen in the browser without a request.
The exact view of a layout is KLayout's, on the written GDS.

The page routes the circuit too. Its form holds the settings of the
technology and of the task (`form`), each a flag of the command line; a
run is the run of the command line with those flags, in a process of its
own that the page can stop (`run`, `child`), and comes back as a
`run_result.RunResult`. The stages are shown while it goes on, then the
verdict and the routes of the written layout as centre lines with their
width (`routes_data`).

Only `server.py` needs `starlette` and `uvicorn`, the optional extra
`ui`; the other modules need nothing beyond the router's own
dependencies.
"""
