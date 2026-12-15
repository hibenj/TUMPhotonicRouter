"""Made-up archives of yardstick runs, as `scripts/results/run_and_archive.sh` leaves them.

For the tests of the yardstick table and its report that read a results
root without routing anything.
"""

from __future__ import annotations

from pathlib import Path


def summary_line(ok: str, groups: object = "-", over_tolerance: object = "-", nets: int = 4) -> str:
    """A SUMMARY line as a run prints it, of its fields those that are read."""
    return (
        f"SUMMARY benchmark=x ok={ok} nets={nets} failed_attempts=- plm_groups={groups} "
        f"plm_over_tolerance={over_tolerance} meander_inserted_um=- gds_length_errors=- total_s=0.1\n"
    )


def archive_a_run(
    root: Path, case: str, stamp: str, rc: int | None, log: str | None, config: str = "plm"
) -> Path:
    """A made-up archive of one run as `run_and_archive.sh` leaves it; no log when `log` is None."""
    run = root / case / config / stamp
    run.mkdir(parents=True)
    ended = "" if rc is None else f"rc={rc} wall=3s end=2026-12-15T06:00:03+01:00\n"
    (run / "run.txt").write_text(f"config={config} benchmark={case} commit=abc1234\n{ended}")
    if log is not None:
        (run / "run.log").write_text(log)
    return run
