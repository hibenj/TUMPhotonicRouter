# 0004: One source for the settings of the kernel

Status: **proposal** (2026-12-08; not agreed). Written from
[issue 48](https://github.com/hibenj/TUMPhotonicRouter/issues/48). Section
4 holds three choices that are open; nothing of the design is built. If
[design note 0003](https://github.com/hibenj/TUMPhotonicRouter/pull/95) is
agreed, its choice 4.3 (the binding) is answered here for the
configuration.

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

Non-goals:

- No setting changes its name, its default or its meaning.
- The flow options and the classes only the package reads stay as they are.
- Which settings can be removed is a question of its own (section 4.3).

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

After that a setting is written in `config.py` (field and default), in
`config.rs` (field and default) and in the overlay table: three files in
place of four, the default twice in place of three times, and the check
names a difference.

**The reference in two parts.** `generate_config_reference.py` writes the
settings that change a result first and the diagnostics (`KernelDiagnostics`,
`FlowDiagnostics`, the debug options of the flow) in a second part, each
with a sentence that says which of the two it is.

## 4. Alternatives considered, and three open choices

**4.1 How the value crosses.**

- *Read by field name in the kernel (proposed).* Two ways to build it:
  the crate `serde` with a derive on the four structs (a new dependency of
  `router-core`), or a hand-written reader of a Python
  dictionary in `router-py` (no dependency; one line per field, so a field
  is again written in the binding, but once and checked). *Open: which of
  the two.*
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

**4.2 The environment.** Today every kernel setting and many of the
package can be set by a variable. *Proposed:* keep it; the experiments of
`experiments/` and the scripts of the results use the variables. *Open:*
whether the variables of settings that change a result should go, so that
a result is determined by the configuration a run prints; that would
change how the experiments are started.

**4.3 Settings nobody uses.** Issue 48 asks which settings no pinned
circuit and no experiment uses. This note does not answer it. *Proposed
way to find out:* a script that lists, per setting, the experiments and
scripts that set it and the tests that take the non-default branch; the
list is then a decision per setting (record 0005 says how unused code is
treated).

## 5. Effect on the pins

None is expected: the values that reach the kernel are the same. Each
slice passes `scripts/check.sh --full`. The round-trip test of
`tests/test_env_overlay.py` stays and is extended to every field.
`python/photonic_router/_rust.pyi` is regenerated and loses the 43
arguments.

## 6. Checks

- The new test of the defaults (section 3), in the fast tests.
- The round trip for every field of the four groups.
- `rust_exceptions`: the exception of the 43-argument constructor goes.

## 7. Slices

1. The kernel's defaults as a value, and the test that compares them
   with the package's. No other change.
2. The nested value in place of the 43 arguments (as 4.1 is decided).
3. The reference in two parts.
4. The list of 4.3, as a script and a table in the pull request.
