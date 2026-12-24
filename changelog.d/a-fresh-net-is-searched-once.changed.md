- A net that has not failed yet is searched once before the probe runs.
  The second try it had (decision of 2026-09-15) repeated the first
  search on an unchanged map since a refused route leaves nothing behind
  (design note 0013): on the 27 paper cells it ran 22 times and failed
  each time. The 13 ADEPT cells and the 62 generated circuits end as
  before. The settings `router.negotiation.budget_first` and
  `budget_first_retry` stay with what they did; their descriptions say
  it without the second try.
