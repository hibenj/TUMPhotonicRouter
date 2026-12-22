#!/usr/bin/env python3
"""Route circuits made from seeds and compare how each run ends with the pin.

    generated_circuits_check.py [--jobs N] [--timeout SECONDS]
    generated_circuits_check.py --update
    generated_circuits_check.py --case random-17 [--keep DIR]
    generated_circuits_check.py --sweep 200 --first-seed 1000 [--limit density=0.4 ...]

`benchmarks/generated.py` makes the circuits; each is routed by
`python -m photonic_router route` in a working directory of its own, so the
command line and its exit codes (decision record 0022) are what is tested.
The verdict is the run's own: it includes the check of the written GDS
(decision record 0023), and this script adds no second one.

Without a mode the cases of `tests/baselines/generated_circuits.json` are
routed. A known failure of a sensible input is pinned there with its issue.
The check is green while every case ends as pinned and red when

- a case that is pinned as routed fails,
- a pinned failure ends in another way (exit code or message),
- a pinned failure routes: its entry is out of date, rewrite it with `--update`,
- a pinned failure names no issue.

`--update` writes the ends of this run into the pin. A failure that ends as
before keeps its issue; a new one gets none, and the check stays red until
somebody writes it in. `--sweep` routes seeds the pin does not hold and lists
the failures by their end; it compares with nothing and ends with 0.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, fields
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from benchmarks.generated import KINDS, Limits, generated_circuit, run_flags

PIN = REPO_ROOT / "tests" / "baselines" / "generated_circuits.json"

#: the exit code of a run that did not end within the time limit
TIMED_OUT = -1

#: one arithmetic thread per run: the runs themselves are what is parallel
#: (measured 2026-12-22: 5.0 s of processor time per run without, 2.0 s with)
_ONE_THREAD = {"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}

_CIRCUIT_FILE = """\
from benchmarks.generated import Limits, generated_circuit


def build_schematic():
    return generated_circuit({kind!r}, {seed}, {limits!r}).schematic
"""


@dataclass(frozen=True)
class Case:
    """A kind and a seed; `random-17` is its name in the pin and on the command line."""

    kind: str
    seed: int

    @classmethod
    def from_name(cls, name: str) -> Case:
        """The case `<kind>-<seed>`; ValueError for any other text."""
        kind, _, seed = name.rpartition("-")
        if kind not in KINDS or not seed.isdigit():
            raise ValueError(
                f"{name!r} is no case: <kind>-<seed> with a kind of {', '.join(KINDS)}"
            )
        return cls(kind, int(seed))

    def __str__(self) -> str:
        return f"{self.kind}-{self.seed}"


@dataclass(frozen=True)
class RunOptions:
    """What every run of one call shares."""

    limits: Limits
    timeout_s: float
    extra_flags: tuple[str, ...] = ()
    keep: Path | None = None


@dataclass(frozen=True)
class End:
    """How a run ended: its exit code and, for a failure, what it said."""

    exit_code: int
    says: str = ""

    @property
    def routed(self) -> bool:
        """Whether the run is in order: exit code 0 and nothing to say."""
        return self.exit_code == 0 and not self.says


@dataclass(frozen=True)
class Pinned:
    """The end a case is held to, and the issue of a failure."""

    end: End
    issue: int | None = None


def message_without_numbers(line: str) -> str:
    """The message with every number as `#`: coordinates and lengths may move
    without the failure becoming another one."""
    return re.sub(r"-?\d+(?:\.\d+)?(?:e-?\d+)?", "#", line)[:200].rstrip()


def end_of_run(exit_code: int, stdout: str, stderr: str) -> End:
    """Read the end of a run from its exit code, SUMMARY line and last error line.

    Exit code 0 without `ok=yes` contradicts itself and is no routed case.
    """
    if exit_code == 0:
        summary = [line for line in stdout.splitlines() if line.startswith("SUMMARY ")]
        if summary and re.search(r"\bok=yes\b", summary[-1]):
            return End(0)
        return End(0, "exit code 0 without ok=yes in the SUMMARY line")
    errors = [
        line for line in stderr.splitlines() if line.startswith(("error: ", "internal error: "))
    ]
    return End(exit_code, message_without_numbers(errors[-1]) if errors else "no error line")


def route(case: Case, options: RunOptions) -> End:
    """Route one case in a directory of its own, `keep/<case>` when it is to stay."""
    limits, keep = options.limits, options.keep
    with tempfile.TemporaryDirectory(prefix=f"generated_{case}_") as scratch:
        work = Path(scratch) if keep is None else keep / str(case)
        work.mkdir(parents=True, exist_ok=True)
        name = f"{case.kind}_{case.seed}"
        circuit_file = work / f"{name}.py"
        circuit_file.write_text(
            _CIRCUIT_FILE.format(kind=case.kind, seed=case.seed, limits=limits), encoding="utf-8"
        )
        flags = [
            *run_flags(generated_circuit(case.kind, case.seed, limits), limits),
            *options.extra_flags,
        ]
        paths = [str(REPO_ROOT / "python"), str(REPO_ROOT)]
        try:
            run = subprocess.run(
                [sys.executable, "-m", "photonic_router", "route", str(circuit_file), *flags],
                cwd=work,
                env={
                    **os.environ,
                    **_ONE_THREAD,
                    "PYTHONPATH": os.pathsep.join(paths),
                    "BROWSER": "/bin/true",
                },
                capture_output=True,
                text=True,
                timeout=options.timeout_s,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return End(TIMED_OUT, f"no result after {options.timeout_s:.0f} s")
        if keep is not None:
            (work / "stdout.txt").write_text(run.stdout, encoding="utf-8")
            (work / "stderr.txt").write_text(run.stderr, encoding="utf-8")
    return end_of_run(run.returncode, run.stdout, run.stderr)


def compare(pinned: dict[Case, Pinned], ends: dict[Case, End]) -> list[str]:
    """What is not as pinned, one line per case; empty when the check is green."""
    problems = []
    for case, pin in pinned.items():
        end = ends[case]
        if pin.end.routed and not end.routed:
            problems.append(f"{case}: new failure, exit code {end.exit_code}: {end.says}")
        elif end.routed and not pin.end.routed:
            problems.append(f"{case}: routes now, pinned as a failure of issue {pin.issue}")
        elif end != pin.end:
            problems.append(
                f"{case}: fails in another way, exit code {end.exit_code}: {end.says} "
                f"(pinned: {pin.end.exit_code}: {pin.end.says})"
            )
        elif not end.routed and pin.issue is None:
            problems.append(f"{case}: a pinned failure without an issue")
    return problems


def updated(pinned: dict[Case, Pinned], ends: dict[Case, End]) -> dict[Case, Pinned]:
    """The pin with the ends of this run; a failure that did not change keeps its issue."""
    return {
        case: pinned[case] if case in pinned and pinned[case].end == end else Pinned(end)
        for case, end in ends.items()
    }


def read_pin(path: Path = PIN) -> dict[Case, Pinned]:
    """The pinned cases: the routed ones by kind and seed, the failures with their end."""
    text = json.loads(path.read_text(encoding="utf-8"))
    pinned = {
        Case(kind, seed): Pinned(End(0)) for kind, seeds in text["routed"].items() for seed in seeds
    }
    for name, failure in text["known_failures"].items():
        end = End(failure["exit_code"], failure["says"])
        pinned[Case.from_name(name)] = Pinned(end, failure["issue"])
    return pinned


def write_pin(pinned: dict[Case, Pinned], path: Path = PIN) -> None:
    """Write the pin sorted by kind and seed, a line per kind and per failure."""
    routed: dict[str, list[int]] = defaultdict(list)
    failures = []
    for case in sorted(pinned, key=lambda case: (case.kind, case.seed)):
        pin = pinned[case]
        if pin.end.routed:
            routed[case.kind].append(case.seed)
        else:
            entry = {"exit_code": pin.end.exit_code, "issue": pin.issue, "says": pin.end.says}
            failures.append(f"    {json.dumps(str(case))}: {json.dumps(entry)}")
    kinds = [f"    {json.dumps(kind)}: {json.dumps(seeds)}" for kind, seeds in routed.items()]
    path.write_text(
        '{\n  "routed": {\n'
        + ",\n".join(kinds)
        + '\n  },\n  "known_failures": {\n'
        + ",\n".join(failures)
        + "\n  }\n}\n",
        encoding="utf-8",
    )


def limits_from(settings: list[str]) -> Limits:
    """The default limits with `field=value` settings; a tuple is written `0,180`."""
    kinds = {field.name: type(field.default) for field in fields(Limits)}
    values: dict[str, object] = {}
    for setting in settings:
        name, _, text = setting.partition("=")
        if name not in kinds:
            raise ValueError(f"no limit is named {name!r}: {', '.join(kinds)}")
        if kinds[name] is tuple:
            values[name] = tuple(int(part) for part in text.split(","))
        else:
            values[name] = kinds[name](text)
    return Limits(**values)  # type: ignore[arg-type]


def _print_groups(ends: dict[Case, End]) -> None:
    """The count per kind, then the failures grouped by what they said."""
    for kind in KINDS:
        of_kind = [end for case, end in ends.items() if case.kind == kind]
        if of_kind:
            codes = Counter(end.exit_code for end in of_kind if not end.routed)
            failed = ", ".join(f"{count} with exit code {code}" for code, count in codes.items())
            routed = sum(end.routed for end in of_kind)
            print(f"{kind}: {routed} of {len(of_kind)} routed{'; ' + failed if failed else ''}")
    groups: dict[End, list[Case]] = defaultdict(list)
    for case, end in ends.items():
        if not end.routed:
            groups[end].append(case)
    for end, cases in sorted(groups.items(), key=lambda item: -len(item[1])):
        print(f"{len(cases)} x exit code {end.exit_code}: {end.says}")
        print(f"    {' '.join(str(case) for case in cases)}")


def _arguments(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--timeout", type=float, default=120.0, metavar="SECONDS")
    parser.add_argument("--update", action="store_true", help="write the ends into the pin")
    parser.add_argument("--case", action="append", default=[], metavar="KIND-SEED")
    parser.add_argument("--keep", type=Path, metavar="DIR", help="keep the files of every run")
    parser.add_argument("--sweep", type=int, metavar="N", help="route N seeds of every kind")
    parser.add_argument("--first-seed", type=int, default=0, metavar="SEED")
    parser.add_argument("--kind", action="append", choices=list(KINDS), help="kinds of --sweep")
    parser.add_argument("--limit", action="append", default=[], metavar="FIELD=VALUE")
    parser.add_argument(
        "--run-flag", action="append", default=[], metavar="FLAG", help="hand FLAG on to every run"
    )
    args = parser.parse_args(argv)
    if (args.limit or args.run_flag or args.keep) and not (args.case or args.sweep):
        parser.error("--limit, --run-flag and --keep need --case or --sweep")
    if args.update and (args.case or args.sweep):
        parser.error("--update writes the whole pin: not with --case or --sweep")
    try:
        args.case = [Case.from_name(name) for name in args.case]
        args.limit = limits_from(args.limit)
    except ValueError as wrong:
        parser.error(str(wrong))
    return args


def main(argv: list[str] | None = None) -> int:
    """Route the cases the arguments name; 1 when the pinned ones do not end as pinned."""
    args = _arguments(argv)
    pinned = read_pin()
    if args.case:
        cases = args.case
    elif args.sweep:
        seeds = range(args.first_seed, args.first_seed + args.sweep)
        cases = [Case(kind, seed) for kind in args.kind or KINDS for seed in seeds]
    else:
        cases = list(pinned)
    options = RunOptions(
        limits=args.limit,
        timeout_s=args.timeout,
        extra_flags=tuple(args.run_flag),
        keep=args.keep.resolve() if args.keep else None,
    )
    started = time.monotonic()
    with ThreadPoolExecutor(max(1, args.jobs)) as pool:
        results = pool.map(lambda case: route(case, options), cases)
        ends = dict(zip(cases, results, strict=True))
    seconds = time.monotonic() - started
    if args.case or args.sweep:
        _print_groups(ends)
        print(f"generated circuits: {len(cases)} routed in {seconds:.0f} s, nothing compared")
        return 0
    if args.update:
        pinned = updated(pinned, ends)
        write_pin(pinned)
    problems = compare(pinned, ends)
    for problem in problems:
        print(problem)
    failures = sum(not pin.end.routed for pin in pinned.values())
    print(
        f"generated circuits: {len(problems)} of {len(cases)} not as pinned ({seconds:.0f} s)"
        if problems
        else f"generated circuits: all {len(cases)} end as pinned, "
        f"{failures} of them known failures ({seconds:.0f} s)"
    )
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
