"""The thin graphical interface: one local page (issue 42).

`python -m photonic_router ui [circuit]` starts a small server on
127.0.0.1 and prints the address of the page. The page shows the circuit
that was read as it is placed, and draws it itself: the server sends the
circuit as data (`circuit_data.circuit_data`: the kinds of component
with outline and ports, the instances with their place, the nets), and
panning, zooming and picking happen in the browser without a request.
The exact view of a layout is KLayout's, on the written GDS.

`circuit_data.py` needs nothing beyond the router's own dependencies.
`server.py` needs `starlette` and `uvicorn`, the optional extra `ui`.
"""
