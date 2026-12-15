# 0004: One source for the settings of the kernel

Status: **agreed by the repository owner on 2026-12-09**, with the
decisions written in section 4: the crate `serde`, no environment
variables, and three classes of settings. Written from
[issue 48](https://github.com/hibenj/TUMPhotonicRouter/issues/48). Slices
1 to 5 of section 7 are on `main` (pull requests 109, 113, 117 to 124 and
126); slices 6 and 7 are not built. Section 1 describes the state before
them: the overlay of the environment (`env_overlay.py`) is gone.

## 1. Context

The settings of a run are frozen dataclasses in
`python/photonic_router/config.py` (`RoutingConfig`, eleven classes) and
`flow_options.py`. `docs/CONFIGURATION.md` is generated from them. Most of
the classes are read by the package only and are written once.

Four classes are read by the kernel: `NegotiationConfig` (10 fields),
`SearchOverrides` (4), `CrossingEngineConfig` (1) and `KernelDiagnostics`
(27), 42 fields together. Each of these 42 is written by hand in four
files. For `history_on_first_attempt`, the last one added:

| File | Places | What |
| --- | --- | --- |
| `python/photonic_router/config.py` | 2 | the field with its default; the keyword of `RouterConfig.to_rust` |
| `crates/router-py/src/types.rs` | 5 | the field of `PyRouterConfig`, its default in the signature, the argument of the constructor (43 arguments), the assignment, the copy into the kernel's struct |
| `crates/router-core/src/config.rs` | 2 | the field; its value in `Default` |
| `python/photonic_router/env_overlay.py` | 1 | the name of the environment variable |

Ten places, and the default is written three times. A test
(`tests/test_env_overlay.py`, the round trip of `to_rust`) reads the values
back from the binding; nothing compares the kernel's `Default` with the
defaults of the package.

The kernel reads no environment variable itself; every one of the 83
`PHOTONIC_ROUTER_*` names in the code comes in through the overlay of the
package. 27 of the 42 kernel settings and the 8 fields of `FlowDiagnostics`
only trace or dump; `CONFIGURATION.md` lists them in sections of their own
but in the same document and the same table form as the settings that
change a result.

## 2. Goals and non-goals

Goals (goal 5 of `PURPOSE.md` section 4; goals 1 and 2 must not move):

- A setting of the kernel is written in two places, one per language,
  and a check fails when the two differ in name, type or default.
- The list of settings that change what is routed can be read without
  the switches that only trace.
- A setting is set in Python or on the command line and nowhere else, and
  a run prints what differs from the defaults (decided in 4.2).
- A value that nobody sets and that makes no sense to set alone is a named
  constant of the code and not a setting (decided in 4.3).

Non-goals:

- No setting that stays changes its default or its meaning.
- The folders of `experiments/` are records of their day and are not
  rewritten; the results of the paper are reproduced from their frozen
  state.

## 3. Design

**The package's dataclasses stay the source a person edits; the binding
stops repeating them.** `RouterConfig.to_rust` hands the four groups to
the kernel as one nested value, and the kernel reads it into its own
`RouterConfig` by field name, refusing a name it does not know and a
value of the wrong type. `PyRouterConfig` with its 43 arguments, its
defaults and its copy goes; `types.rs` keeps a constructor that takes the
one value. The two `ALL_NETS` forms of the trace settings become one enum
on the kernel's side, read from a string or a list.

**A check holds the two sides.** A new function of the binding returns
the kernel's `RouterConfig::default()` as the same nested value. A test
compares it with `dataclasses.asdict(RouterConfig())`, field by field: a
setting added on one side only, or a default changed on one side only,
fails the fast tests.

After that a setting is written in `config.py` (field and default) and in
`config.rs` (field and default): two files in place of four, since the
overlay of the environment goes (4.2), the default twice in place of three
times, and the check names a difference.

**The reference in three parts.** `generate_config_reference.py` writes a
user's settings first, an expert's settings second and the diagnostics
(`KernelDiagnostics`, `FlowDiagnostics`, the debug options of the flow)
third, each with a sentence that says which it is (the classes of 4.3).

## 4. Alternatives considered, and three choices

**4.1 How the value crosses.**

- *Read by field name in the kernel (proposed).* Two ways to build it:
  the crate `serde` with a derive on the four structs (a new dependency of
  `router-core`), or a hand-written reader of a Python
  dictionary in `router-py` (no dependency; one line per field, so a field
  is again written in the binding, but once and checked). *Decided on
  2026-12-09: `serde`.*
- *Generate `types.rs` and `config.rs` from `config.py`.* One source in
  the full sense. Rejected for now: the kernel would not build without
  the package's generator, and generated Rust is reviewed by nobody.
- *The kernel's structs as Python classes (`#[pyclass]` per group), and no
  dataclasses for the four groups.* One source on the kernel's side.
  Rejected: the reference and the overlay are generated from the
  dataclasses and their comments, and the frozen-dataclass form is what
  the rest of the configuration uses.
- *Leave the three forms and add only the check of the defaults.* The
  cheapest step, and the first slice of this note in any case.

**4.2 The environment.** Until now every kernel setting and many of the
package could be set by a variable (`env_overlay.py`). Of the names of
section 1, 51 are written out whole in the package (the others are put
together from parts and are not in this count); of these 51: 14 are set by a script or a benchmark of today,
6 by experiments only, 31 by nothing but tests. *Decided on 2026-12-09:
the variables go.* A setting is set through the configuration in Python
or on the command line: a setting a user chooses keeps its own flag, and
every other one is reached by one general flag, `--set <group>.<field>=<value>`,
which refuses a name it does not know. The scripts of today
(`scripts/results/ablation.sh` and the others) move to the flag. The
alternative, to keep the variables because the experiments use them, was
rejected: a result should be determined by the configuration a run
prints, not by the shell it was started from.

**4.3 Three classes of settings.** *Decided on 2026-12-09:* every setting
is put into one of three classes.

| Class | What | How it is set |
| --- | --- | --- |
| a user's setting | what is chosen for a circuit: grid, clearances, bend radius, crossing mode, path-length matching | its own flag, and Python |
| an expert's setting | what an experiment or an ablation changes: budgets, switches of the repair, weights | `--set` and Python; listed apart, as changing results |
| a constant | what nobody sets and what makes no sense to set alone | not at all; a named constant with its reason |

The diagnostics (traces, dumps) change no result; they are reached by
`--set` and listed apart. The class of each setting is proposed from a
script that lists, per setting, the scripts and experiments that set it
and the tests that take the non-default branch. *A setting becomes a
constant only after the owner has seen its row of that table*;
record 0005 says how unused code is treated.

## 5. Effect on the pins

None is expected: the values that reach the kernel are the same, and a
constant takes the default the setting had. Each slice passes
`scripts/check.sh --full`. The round-trip test of
`tests/test_env_overlay.py` stays, under a name that fits, and is extended
to every field.
`python/photonic_router/_rust.pyi` is regenerated and loses the 43
arguments.

## 6. Checks

- The new test of the defaults (section 3), in the fast tests.
- The round trip for every field of the four groups.
- `rust_exceptions`: the exception of the 43-argument constructor goes.

## 7. Slices

1. The kernel's defaults as a value, and the test that compares them
   with the package's. No other change.
2. The script and the table of 4.3, with a proposed class per setting.
   No change of behaviour.
3. `--set` on the command line, and a run prints what differs from the
   defaults; the scripts of today move to it.
4. The overlay of the environment is removed.
5. The settings of the third class become constants, after the table was
   seen.
6. The nested value through `serde` in place of the 43 arguments.
7. The reference in parts: a user's settings, an expert's, diagnostics.
