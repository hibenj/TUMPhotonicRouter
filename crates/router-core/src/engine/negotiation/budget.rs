//! The negotiated loop's search-budget ladder: which expansion budget each
//! attempt of a net's per-round sequence runs under.

use crate::config::NegotiationConfig;

/// One step of a net's per-round attempt sequence, in the order the loop
/// runs them: the plain search and the post-rip-up search. The braid
/// passes that follow every committed route set `NEGOTIATED_BUDGET_BRAID`
/// at their own call sites (`braid.rs`, `search_calls.rs`) and are not on
/// this ladder. There are no probe-guided and direct-crossing steps (the
/// 27-cell ablation of 2026-10 found them inert) and no second try of a
/// net that has not failed (design note 0013, slice 2: it repeated the
/// first search on an unchanged map).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AttemptKind {
    First,
    PostRipUp,
}

/// The rule that gives one attempt its expansion budget. `None` means
/// unbounded (the benchmark's full behaviour).
pub(crate) trait BudgetSchedule {
    fn budget(
        &self,
        kind: AttemptKind,
        failed_count: u32,
        round: u32,
        max_rounds: u32,
    ) -> Option<u64>;
}

/// The expansion budget of one search of the negotiated loop's per-net
/// turn. A net that has not failed yet (`failed_count == 0`) is searched
/// at `budget_first_retry`, and the search after the rip-up of that same
/// turn runs at `budget_first`; a net that has failed before gets
/// `budget_retry` for both. The last round (`round == max_rounds`) is
/// always unbounded.
pub(crate) fn negotiated_search_budget(
    kind: AttemptKind,
    failed_count: u32,
    round: u32,
    max_rounds: u32,
    negotiation: &NegotiationConfig,
) -> Option<u64> {
    if round == max_rounds {
        return None;
    }
    if failed_count > 0 {
        return Some(negotiation.budget_retry);
    }
    match kind {
        AttemptKind::First => Some(negotiation.budget_first_retry),
        AttemptKind::PostRipUp => Some(negotiation.budget_first),
    }
}

/// The ladder the negotiated loop runs: `negotiated_search_budget`. The
/// braid budget is a constant set at the braid call sites themselves
/// (`braid.rs`, `search_calls.rs`), not from here.
pub(crate) struct LadderBudgets<'a>(pub &'a NegotiationConfig);

impl BudgetSchedule for LadderBudgets<'_> {
    fn budget(
        &self,
        kind: AttemptKind,
        failed_count: u32,
        round: u32,
        max_rounds: u32,
    ) -> Option<u64> {
        negotiated_search_budget(kind, failed_count, round, max_rounds, self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The defaults of the three configured budgets are the numbers the
    /// paper ran (2 M / 10 M / 30 M); every other test here reads the
    /// configuration, so this is the one place the numbers are pinned.
    #[test]
    fn negotiation_config_budget_defaults_are_the_paper_numbers() {
        let negotiation = NegotiationConfig::default();
        assert_eq!(negotiation.budget_first, 2_000_000);
        assert_eq!(negotiation.budget_first_retry, 10_000_000);
        assert_eq!(negotiation.budget_retry, 30_000_000);
    }

    /// Every `AttemptKind` at the call site the loop uses it from, fresh
    /// net and already-failed net, mid-run round, with configured values.
    #[test]
    fn ladder_budgets_match_the_loops_call_sites() {
        let negotiation = NegotiationConfig {
            budget_first: 111,
            budget_first_retry: 222,
            budget_retry: 333,
            ..NegotiationConfig::default()
        };
        let budgets = LadderBudgets(&negotiation);

        // A net that has not failed: its search, then the one after the
        // rip-up of the same turn.
        assert_eq!(budgets.budget(AttemptKind::First, 0, 1, 8), Some(222));
        assert_eq!(budgets.budget(AttemptKind::PostRipUp, 0, 1, 8), Some(111));
        // A net that has failed before: one budget for both.
        assert_eq!(budgets.budget(AttemptKind::First, 1, 1, 8), Some(333));
        assert_eq!(budgets.budget(AttemptKind::PostRipUp, 2, 1, 8), Some(333));
    }

    /// The last round: the plain searches go unbounded.
    #[test]
    fn ladder_budgets_in_the_last_round_unbound_the_plain_searches() {
        let negotiation = NegotiationConfig::default();
        let budgets = LadderBudgets(&negotiation);

        assert_eq!(budgets.budget(AttemptKind::First, 0, 8, 8), None);
        assert_eq!(budgets.budget(AttemptKind::First, 1, 8, 8), None);
        assert_eq!(budgets.budget(AttemptKind::PostRipUp, 0, 8, 8), None);
        assert_eq!(budgets.budget(AttemptKind::PostRipUp, 1, 8, 8), None);
    }
}
