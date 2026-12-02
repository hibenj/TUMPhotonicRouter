# Standards

The rules of this repository, one document per subject. What the router is
for and how it is built are not here: [`../PURPOSE.md`](../PURPOSE.md),
[`../ARCHITECTURE.md`](../ARCHITECTURE.md). A decision of the owner that a
rule rests on is a record under [`../adr/`](../adr/README.md).

| Subject | Document | Checked by |
| --- | --- | --- |
| How code is written, and where the code is still short of the rules | [`CODING.md`](CODING.md) | `scripts/check.sh`: lint, types and the quality ratchet; `tests/test_coding_standards.py` holds the document to the tools |
| How a change is cut, committed and handed in as a pull request | [`CHANGES.md`](CHANGES.md) | review; the pull request template |

A new standard is a new file here and a row in this table, with what
checks it or the words "not checked".
