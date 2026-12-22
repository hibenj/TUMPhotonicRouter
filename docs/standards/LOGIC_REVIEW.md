# Logic review

Status: **adopted by the repository owner on 2026-12-03**, after the first
review run under it ([`../reviews/2026-12-02.md`](../reviews/2026-12-02.md)).

A logic review asks whether the repository makes sense from the top down:
the pipeline, the rules it is written by, the harnesses that check it and
the workflow in which a contributor or an agent changes it. It changes no
code. Its result is a list of findings; what is done about a finding is the
owner's to say. A choice between alternatives becomes a record under
[`../adr/`](../adr/README.md); any other answer is a direction and is
written where the finding is tracked (record 0011).

What the code is for is [`../PURPOSE.md`](../PURPOSE.md); the review measures
against it and does not restate it.

## 1. What is reviewed, and in which order

The order is from the general to the specific (the order of an
architecture evaluation, source 1): a later object is judged against the
earlier ones.

| | Object | Where it is |
| --- | --- | --- |
| A | the purpose and the decisions | `PURPOSE.md`, `adr/` |
| B | the pipeline, stage by stage | `ARCHITECTURE.md` section 2 and the code of each stage |
| C | the rules | the documents of this folder, `CONTRIBUTING.md` |
| D | the harnesses | `scripts/check.sh`, `scripts/quality_ratchet.py`, `scripts/logic_check.py`, the two gates, `scripts/generated_circuits_check.py`, `scripts/private_circuits_check.py`, `scripts/check_installation.sh`, `scripts/pin_reasons.py`, `.github/workflows/ci.yml`, the review of a pull request (`.github/workflows/claude-review.yml`), the pins under `tests/baselines/` |
| E | the workflow of a change | the agent's instruction file (`CLAUDE.md`), the map of the documents, the tools a slice is checked with, how a decision reaches the repository |

## 2. The questions

Each question is asked of every item of its object (every stage, every
rule, every check). The source of a question is in brackets; the numbers
are section 7.

**A. Purpose and decisions**

1. Is each goal and non-goal specific enough to decide a case with? Name a
   case from the code that it does not decide.
2. Has each goal a scenario it can be tested by: a stimulus, a response
   and a measure ("a second search strategy is added by touching at most
   N files", "cell X routes in at most T seconds")? A goal without one is
   a finding; the measure is the owner's to set. [1, 12]
3. Does a decision contradict another, or the code as it is?
4. Does each decision name what was not chosen, and when it was made? [12]

**B. Each stage of the pipeline**

The first four questions are the review's main ones: what the router is
to do, why it does it in exactly this way, and whether that makes sense.

1. **What is it for?** The stage's job, stated against the output
   contract and the goals of `PURPOSE.md`, not against its own code.
   [1, 11]
2. **How does it do it?** The mechanism in a few sentences, as the code
   has it, and whether `ARCHITECTURE.md` says the same. [1, 12]
3. **Why in this way?** Which reason is written down, and where (a
   document, a decision record, the paper)? Which alternatives exist,
   and why were they not taken? A stage whose reason is written nowhere
   is a finding of its own: a later reader can only accept it blindly or
   change it blindly. [11, 13, 12]
4. **Does it make sense?** Does the mechanism serve the job: do its
   parts fit together, does every step do work that a later step or the
   result needs, does the reason of question 3 still hold for the code as
   it is now? [3, 1]
5. What does it receive and what does it hand on, and does the next stage
   read what is handed on? (`PURPOSE.md` 6, rule 2)
6. Which ways lead through it? For each second way: which input reaches
   it, and is that input already handled by another way? (rules 1 and 3)
7. Is a fact held twice, or a value in two units? (rules 4 and 5)
8. Modularity: can one component be changed with minimal impact on the
   others? What would have to be edited to exchange one way for another,
   and is there a seam (an interface, a trait, a list of strategies) where
   it could be done? [2]
9. Analysability: can the effect of a change to this stage be assessed
   before running everything, by a statement of the logic harness or a
   test? [2]
10. Is it more general than its callers need? [3]

**C. Each rule**

1. Does it pull its weight: which problem, shown in existing code, does it
   prevent? [4]
2. Is it checked by a tool, and if not, does the document say so? [5]
3. Is it worked around: how many exceptions (`#[expect]`, `noqa`, entries
   in an exception list) does it have, and do they repeat one reason? [4]
4. Is the decision behind it written down with its reason? [4]

**D. Each harness and each check in it**

1. Does the check fail when the code is broken? Shown by breaking the
   code, not by reading the check. [3, 6]
2. Is it independent of what it checks: does it measure the result, or
   the bookkeeping of the code under test? [6]
3. What does it not cover, and does a document say so?
4. Can the check be made to pass by editing the check or its pin, and
   what stands against that? [7]
5. Does it end in pass or fail with the evidence in its output, and what
   does a run cost in time? [8]

**E. The workflow**

1. Is the instruction file (`CLAUDE.md`, held to 40 lines by
   `tests/test_coding_standards.py`) a map: short (under 200 lines), pointing to
   the documents, holding only what cannot be found by reading the
   repository, with commands that can be run as written? [8, 9]
2. Does the workflow rely on something the repository does not hold
   (tools, fingerprints, notes, memory)? What cannot be seen from the
   repository does not exist for the next contributor. [9]
3. Is a rule that must hold enforced by a tool, or only written as text?
   [8]
4. Does a unit of work end in a state that could be merged, with a record
   of what was done and checked? [7]
5. Which decisions are the owner's, where is each recorded, and can a
   reader tell a decision from a proposal? [9]
6. Are the documents kept true by a check (generated files, links,
   numbers that are also pins)? [9]

## 3. Evidence

Technical facts and data overrule opinion [3]. A finding names its
evidence, and the kind of evidence is stated:

| Claim | Evidence that counts |
| --- | --- |
| "no run reaches this" | a probe (a temporary panic or counter) over the required cells, the tests and the private circuits, with the counts |
| "this cannot happen" | an argument from the code with file and line, and a search that tried to produce the case, with its size |
| "this check does not catch X" | the code broken on purpose and the check's output |
| "these two are the same" | both run on the same inputs, with the number of inputs |
| "this is read by nothing" | the search and its result |

A claim with an argument only, and no run, is marked **reading of the
code**.

## 4. A finding

One entry per finding, in a file under `docs/reviews/` named by date:

| Field | Content |
| --- | --- |
| id | object letter, question number, running number (`B2-03`) |
| where | file and line, or document and section |
| statement | what is the case, in one or two sentences |
| evidence | as in section 3 |
| class | **major**: a wrong result is possible, a required property is unchecked, or a rule is contradicted; **minor**: everything else [10] |
| kind | defect, risk, trade-off, or question [1] |
| recommendation | one, with what it would cost and what it could move |
| decision | empty until the owner decides; then the record's number |

Things that are in order are listed too, in one line each [1, 3]: a
reader must see what was looked at.

## 5. When, entry and exit

**When**: at the close of every version (0.1, 0.2 and so on), and when a
rule has visibly failed: what a document forbids happened all the same,
or a check that should have failed passed. In the second case the review
may be held to the objects the failure touches, and its report says so.

**Entry** [10]: the tree is clean and on `main`; `scripts/check.sh --full`
passes on it; the documents of section 1 exist.

**Exit**: every item of every object has an answer to each of its
questions or the entry "not reviewed" with the reason; every major finding
has its evidence run, not read; the report says which parts were not
reviewed [3].

## 6. After the review

1. The owner decides each finding; a choice between alternatives is a
   record under `adr/`, any other answer a direction (record 0011).
2. A decided finding becomes a slice, in a pull request of its own
   ([`CHANGES.md`](CHANGES.md)); one that changes how a stage works gets a
   design note first ([`DESIGN_NOTES.md`](DESIGN_NOTES.md)).
3. A rule that a decision creates gets an automated check where one is
   possible, so that it is kept continually and not only at the next
   review [5]; where none is possible the document says "not checked".

## 7. Sources

1. Architecture Tradeoff Analysis Method, Software Engineering Institute:
   the order from general to specific; first the goals, then how the
   architecture addresses them, then the analysis of each approach; the
   outputs risks, non-risks and trade-offs.
2. ISO/IEC 25010, maintainability: modularity ("a change to one component
   has minimal impact on other components"), analysability, modifiability,
   testability.
3. Google engineering practices, "What to look for in a code review" and
   "The standard of code review": design first; "will the tests actually
   fail when the code is broken"; whether the pieces make sense together
   and do what was intended; over-engineering; facts over opinion;
   noting what was reviewed.
4. Software Engineering at Google, chapter 8, "Style guides and rules":
   "rules must pull their weight"; decisions backed by evidence; a rule
   that is worked around is re-examined.
5. Thoughtworks Technology Radar, "Architectural fitness function":
   architectural properties as automated, continual checks.
6. "How SQLite is tested": harnesses kept separate from each other;
   coverage as "a test of the test suite"; mutation of branches to verify
   that each makes a difference.
7. Anthropic, "Effective harnesses for long-running agents": a session
   ends in a state fit to merge, with a progress record; tests are not
   edited to pass.
8. Claude Code documentation, "Best practices" and "How Claude remembers
   your project": an instruction file under 200 lines with what cannot be
   found in the repository; checks that return pass or fail with evidence;
   instructions are context, hard rules belong in tools.
9. OpenAI, "Harness engineering": the instruction file as a map; the
   repository as the system of record; documents kept fresh by checks;
   humans steer.
10. Fagan inspection: entry and exit criteria; defects classed major or
    minor.
11. "Design docs at Google" (Malte Ubl): context, goals and non-goals, the
    design, and the alternatives considered, showing "why the selected
    solution is the best given the project goals".
12. arc42, sections 4 and 9: "motivate what you have decided and why you
    decided that way"; judge an approach by the problem statement and the
    quality goals; document rejected alternatives and the criteria.
13. Michael Nygard, "Documenting architecture decisions": without the
    motivation of a decision a newcomer can only blindly accept or blindly
    change it.
