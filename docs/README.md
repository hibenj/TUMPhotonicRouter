# The documents

Each question has one document that answers it. A document holds no copy
of another; it points to it.

| Question | Document |
| --- | --- |
| What is the router for, what counts as correct, how is code judged? | [`PURPOSE.md`](PURPOSE.md) |
| How does it work, stage by stage; what does a stage guarantee and how does it fail? | [`ARCHITECTURE.md`](ARCHITECTURE.md) sections 2, 2.17 and 8.1 |
| What is always true of the code? | [`ARCHITECTURE.md`](ARCHITECTURE.md) section 10 |
| Which rules does a change have to meet? | [`standards/`](standards/README.md) |
| What did the owner decide, and why? | [`adr/`](adr/README.md) |
| Why is a larger change built the way it is? | [`design/`](design/0001-the-verdict-of-a-run.md), one note per change; the form is [`standards/DESIGN_NOTES.md`](standards/DESIGN_NOTES.md) |
| What did a review of the repository find, and what is open after it? | [`reviews/2026-12-02.md`](reviews/2026-12-02.md), [`reviews/2026-12-02-open-points.md`](reviews/2026-12-02-open-points.md); the method is [`standards/LOGIC_REVIEW.md`](standards/LOGIC_REVIEW.md) |
| Does each step of the router make sense, and what should stage C ask? | [`reviews/2026-12-23-logic-pass.md`](reviews/2026-12-23-logic-pass.md) (part 1 of issue 239: by reading, with what part 2 has to measure) |
| How do I route a circuit and read what the run says? | [`USER_GUIDE.md`](USER_GUIDE.md); the files of its worked example "a GDS of your own" are in [`examples/own_gds/`](examples/own_gds/) |
| How do I change the router, from the stage to the merged pull request? | [`DEVELOPER_GUIDE.md`](DEVELOPER_GUIDE.md) |
| What does a word mean here (band, lane, runway, stub, probe, window)? | [`GLOSSARY.md`](GLOSSARY.md) |
| How do I build, test and check? | [`../CONTRIBUTING.md`](../CONTRIBUTING.md) |
| Which settings exist? | [`CONFIGURATION.md`](CONFIGURATION.md) (generated) |
| Where are all of these on one site, with a search? | built by `.venv/bin/python scripts/build_site.py`, which names the folder it wrote (needs the extra `site`: `.venv/bin/pip install -e ".[site]"`); every link of the site is followed after the build. Not published yet (issue 216) |
| What does a module, a class or a function of the code do? | the reference built from the docstrings and doc comments by `.venv/bin/python scripts/build_reference.py` (pages under `build/reference/python/` and `target/doc/`; not in the repository) |
| What does a route cost in the search, and where do the weights come from? | [`COST_WEIGHTS.md`](COST_WEIGHTS.md) |
| Which numbers are pinned, and where do they come from? | [`reproduction/PAPER.md`](reproduction/PAPER.md), [`reproduction/PLM.md`](reproduction/PLM.md) |
| Which circuits is the path-length matching measured on, and which of them work? | [`reproduction/PLM_YARDSTICK.md`](reproduction/PLM_YARDSTICK.md) |
| What changed, and why? | [`../CHANGELOG.md`](../CHANGELOG.md), and the entries not collected into it yet under [`../changelog.d/`](../changelog.d/README.md) |
| How is the Rust toolchain set up on Windows? | [`WINDOWS_RUST_TOOLCHAIN.md`](WINDOWS_RUST_TOOLCHAIN.md) |

[`history/`](history/README.md) describes earlier states of the repository,
not the code as it is.

The JSON files in this folder are pinned data that scripts read
(`routed_results.json`, `paper_table_sources.json`, `paper_crossing_bounds.json`,
`plm_baseline.json`, `plm_yardstick.json`, `astar_quality_baseline.json`); the documents under
`reproduction/` say where each comes from.
