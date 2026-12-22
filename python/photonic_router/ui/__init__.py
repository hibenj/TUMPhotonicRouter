"""The thin graphical interface: one local page (issue 42).

`python -m photonic_router ui [circuit]` starts a small server on
127.0.0.1 and prints the address of the page. The page shows the circuit
that was read as it is placed. The layout is never sent to the browser:
the server draws it with KLayout (`view.CircuitView`) and sends images,
one per pan or zoom.

`view.py` needs nothing beyond the router's own dependencies.
`server.py` needs `starlette` and `uvicorn`, the optional extra `ui`.
"""
