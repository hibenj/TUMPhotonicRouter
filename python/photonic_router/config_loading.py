"""Build the routing configuration for one run.

Precedence, lowest to highest: the dataclass defaults, the benchmark's
``[config]`` table of ``benchmarks/<name>.toml``, the process environment (a
variable already in the environment beats the benchmark's block). The block
is applied through the same overlay table as the environment, and the process
environment is never written. Command-line flags are separate: ``cli.py``
turns them into the ``FlowOptions`` of ``flow_options.py``.
"""

from __future__ import annotations

import os
from collections.abc import Mapping

from photonic_router.config import RoutingConfig
from photonic_router.env_overlay import apply_env_overlay


def build_config(
    stable_env: Mapping[str, str] | None = None,
    environ: Mapping[str, str] | None = None,
) -> RoutingConfig:
    """Defaults, then the benchmark's stable block, then the environment.

    ``stable_env`` holds ``PHOTONIC_ROUTER_*`` names exactly as a benchmark
    file's ``[config]`` table declares them (with the prefix). ``environ`` defaults to
    ``os.environ``; pass a mapping in tests. A name present in both is taken
    from ``environ``. Values are parsed by the overlay's per-variable rules,
    so an invalid value raises here instead of at first use."""
    config: RoutingConfig = RoutingConfig()
    if stable_env:
        config = apply_env_overlay(config, stable_env)
    process_env = os.environ if environ is None else environ
    return apply_env_overlay(config, process_env)
