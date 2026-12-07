//! Crossing-specific routing configuration and guidance.
//!
//! This module intentionally stays independent from the A* hot path.  The
//! router can own a [`CrossingContext`] without consulting it until crossing
//! routing is explicitly enabled.

use rustc_hash::FxHashSet;

use crate::obstacle_map::NetId;

/// Whether nets may cross each other, what a crossing costs in the
/// search and how much room it reserves.
#[derive(Clone, Debug, PartialEq)]
pub struct CrossingConfig {
    /// Whether crossing routing is on. When false the router searches no
    /// route that crosses another net.
    pub enabled: bool,
    /// Search cost added to a route per crossing, in the units of the route
    /// cost, unless the guidance prices the pair
    /// (`CrossingGuidance::planned_crossing_loss`). The Python binding
    /// rejects a negative or non-finite value.
    pub crossing_loss: f64,
    /// Half size of a crossing element in cells: a crossing reserves every
    /// cell within this distance of its centre on both axes, and the value
    /// adds to the straight margin required around a crossing. 0 reserves
    /// the centre cell only; the Python binding rejects a negative value.
    pub crossing_half_size_cells: i32,
}

impl Default for CrossingConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            crossing_loss: 0.0,
            crossing_half_size_cells: 0,
        }
    }
}

/// An unordered pair of nets, stored with the smaller id first so that
/// `(a, b)` and `(b, a)` are the same pair.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct CrossingPair {
    /// The smaller of the two net ids.
    pub low_net_id: NetId,
    /// The larger of the two net ids.
    pub high_net_id: NetId,
}

impl CrossingPair {
    /// The pair of `a` and `b`, given in either order.
    pub fn new(a: NetId, b: NetId) -> Self {
        if a <= b {
            Self {
                low_net_id: a,
                high_net_id: b,
            }
        } else {
            Self {
                low_net_id: b,
                high_net_id: a,
            }
        }
    }
}

/// The guided router (crossing-guided search): the topology plan's crossing
/// pairs as SOFT guidance. Guidance only changes the search price of a
/// crossing with a planned partner (`planned_crossing_loss`, normally 0);
/// unplanned crossings stay possible at the configured `crossing_loss`, and
/// nothing else in the router consults it. The router has no hard crossing
/// constraints (no whitelist, no per-net expectations) since phase 4 slice A
/// of the 2026-10 do-over.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CrossingGuidance {
    planned_pairs: FxHashSet<CrossingPair>,
    /// Search cost of a crossing with a planned partner, in the units of
    /// the route cost; replaces `CrossingConfig::crossing_loss` for that
    /// pair. Normally 0; the Python binding rejects a negative or
    /// non-finite value.
    pub planned_crossing_loss: f64,
    /// S2: the plan predicts exactly one crossing per pair -- only the first
    /// crossing of a planned partner on a path is discounted, a second one
    /// (a braid) pays the full search price. `false` = every crossing of a
    /// planned partner is discounted (S1 behaviour).
    pub single_discounted_crossing_per_pair: bool,
}

impl CrossingGuidance {
    /// Guidance for the given pairs (each in either order) at the given
    /// price, with only the first crossing of a pair discounted.
    pub fn new(planned_pairs: &[(NetId, NetId)], planned_crossing_loss: f64) -> Self {
        Self {
            planned_pairs: planned_pairs
                .iter()
                .map(|&(a, b)| CrossingPair::new(a, b))
                .collect(),
            planned_crossing_loss,
            single_discounted_crossing_per_pair: true,
        }
    }

    /// The guidance with `single_discounted_crossing_per_pair` set to
    /// `enabled`.
    pub fn with_single_discounted_crossing_per_pair(mut self, enabled: bool) -> Self {
        self.single_discounted_crossing_per_pair = enabled;
        self
    }

    /// Whether the plan has a crossing of the two nets, in either order.
    #[inline]
    pub fn is_planned_pair(&self, net_id: NetId, partner_net_id: NetId) -> bool {
        self.planned_pairs
            .contains(&CrossingPair::new(net_id, partner_net_id))
    }

    /// Number of distinct planned pairs.
    pub fn planned_pair_count(&self) -> usize {
        self.planned_pairs.len()
    }

    /// The plan's pairs as `(net_id, net_id)` tuples, in no particular
    /// order. Exists only so a caller can rebuild a union guidance (e.g.
    /// the probe-guided search in `py_router.rs`'s negotiated engine,
    /// unioning the topology plan's pairs with a probe's own crossing
    /// partners) via `CrossingGuidance::new` -- nothing else needs to
    /// enumerate the set.
    pub fn pairs(&self) -> Vec<(NetId, NetId)> {
        self.planned_pairs
            .iter()
            .map(|pair| (pair.low_net_id, pair.high_net_id))
            .collect()
    }
}

/// The crossing state a router owns: the crossing configuration and,
/// when one is set, the guidance of the topology plan.
#[derive(Clone, Debug, Default)]
pub struct CrossingContext {
    config: CrossingConfig,
    guidance: Option<CrossingGuidance>,
}

impl CrossingContext {
    /// A context with the given configuration and no guidance.
    pub fn new(config: CrossingConfig) -> Self {
        Self {
            config,
            guidance: None,
        }
    }

    /// The guidance, or `None` when none is set.
    #[inline]
    pub fn guidance(&self) -> Option<&CrossingGuidance> {
        self.guidance.as_ref()
    }

    /// Set the guidance, replacing an earlier one.
    pub fn set_guidance(&mut self, guidance: CrossingGuidance) {
        self.guidance = Some(guidance);
    }

    /// Remove the guidance.
    pub fn clear_guidance(&mut self) {
        self.guidance = None;
    }

    /// The crossing configuration.
    #[inline]
    pub fn config(&self) -> &CrossingConfig {
        &self.config
    }

    /// Replace the configuration; the guidance is kept.
    pub fn set_config(&mut self, config: CrossingConfig) {
        self.config = config;
    }

    /// Whether crossing routing is on (`CrossingConfig::enabled`).
    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.config.enabled
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guidance_is_soft_and_survives_a_config_replacement() {
        let mut context = CrossingContext::new(CrossingConfig::default());
        assert!(context.guidance().is_none());
        assert!(!context.is_enabled());

        context.set_guidance(CrossingGuidance::new(&[(5, 3), (7, 9)], 0.0));
        let guidance = context.guidance().expect("guidance set");
        assert_eq!(guidance.planned_pair_count(), 2);
        assert!(guidance.is_planned_pair(3, 5)); // unordered pair
        assert!(guidance.is_planned_pair(5, 3));
        assert!(!guidance.is_planned_pair(3, 7));
        assert_eq!(guidance.planned_crossing_loss, 0.0);
        assert!(guidance.single_discounted_crossing_per_pair); // S2 default

        // the config may be replaced without losing the guidance
        context.set_config(CrossingConfig {
            enabled: true,
            ..CrossingConfig::default()
        });
        assert!(context.is_enabled());
        assert_eq!(
            context
                .guidance()
                .map(|guidance| guidance.planned_pair_count()),
            Some(2)
        );

        context.clear_guidance();
        assert!(context.guidance().is_none());

        context.set_guidance(
            CrossingGuidance::new(&[(1, 2)], 0.0).with_single_discounted_crossing_per_pair(false),
        );
        assert!(
            !context
                .guidance()
                .unwrap()
                .single_discounted_crossing_per_pair
        );
    }
}
