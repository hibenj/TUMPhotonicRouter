//! The meander stage: analytic comb geometry, obstacle-aware search and
//! the registered path-length-matching planner.
//!
//! * `geometry` -- the analytic physical meander planner: a comb of
//!   U-turns in a box, its exact inserted length and footprint.
//! * `search` -- the obstacle-aware layer over it: straight-run
//!   extraction from a centerline, the dense occupancy prefix and sparse
//!   cell indices that answer "is this box free", and the search that
//!   picks the comb of fewest U-turns with a run and a side that take it.
//! * `plan` -- the registered planner the Python path-length-matching
//!   stage drives: routes and their geometries registered once, then the
//!   requirement requests (candidate bundles, the same-edge split) and the
//!   final sequence planned against the shared reserved cells.
//!
//! * `room` -- the room report: per straight run of a registered route
//!   and per side, the free depth, the longest comb the planner's own
//!   checks take there, and who holds the rest.
//!
//! Every public item is re-exported here, so `crate::meander::X` names
//! any of them; the bindings and `geometry_realization` reach the
//! crate-private helpers through the submodule paths.

/// The analytic meander planner: a comb of U-turns in a box.
pub mod geometry;
/// The registered planner the path-length-matching stage drives.
pub mod plan;
/// The room beside a registered route.
pub mod room;
pub mod search;

pub use geometry::*;
pub use plan::*;
pub use room::*;
pub use search::*;
