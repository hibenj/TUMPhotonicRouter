# Standards

The rules of this repository, one document per subject. What the router is
for and how it is built are not here: [`../PURPOSE.md`](../PURPOSE.md),
[`../ARCHITECTURE.md`](../ARCHITECTURE.md). A decision of the owner that a
rule rests on is a record under [`../adr/`](../adr/README.md).

| Subject | Document | Checked by |
| --- | --- | --- |
| How code is written, and where the code is still short of the rules | [`CODING.md`](CODING.md) | `scripts/check.sh`: lint, types and the quality ratchet; `tests/test_coding_standards.py` holds the document to the tools |
| How a change is cut, committed and handed in as a pull request | [`CHANGES.md`](CHANGES.md) | the review by Claude and the pull request template; the review advises, and no check is required for a merge (record [0025](../adr/0025-a-tracked-map-for-agents-and-an-advisory-full-check.md)); the paragraph "Ready" says what has to hold |
| What is written before a change to how a stage works | [`DESIGN_NOTES.md`](DESIGN_NOTES.md) | not checked |
| How the repository is reviewed top down: purpose, pipeline, rules, harnesses, workflow | [`LOGIC_REVIEW.md`](LOGIC_REVIEW.md) | not checked; when it is done and its exit criteria are section 5 |

A new standard is a new file here and a row in this table, with what
checks it or the words "not checked".
