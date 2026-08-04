//! Turn restrictions parsed from OSM `type=restriction` relations.
//!
//! A restriction constrains the transition `from_way → via_node → to_way`:
//!   * `no_*`  (no_left_turn, no_u_turn, …) forbids that specific transition.
//!   * `only_*` (only_left_turn, …) makes that the *only* permitted transition
//!     out of `from_way` at `via_node` — every other turn becomes forbidden.
//!
//! Only single-node `via` restrictions are modeled in v0.2; `via`-way
//! restrictions (rare) are skipped during parsing.
//!
//! `*_u_turn` is a special case: OSM represents "go back the way you came" as
//! `from_way == to_way`, but at a `via` node forced into the graph as a
//! vertex for some other reason (a real intersection, or another
//! restriction's via-node — see `osm::emit_chain`), a single unsplit OSM way
//! can pass straight through `via` as two graph edges that share that same
//! way id. Plain `(via, from_way, to_way)` matching can't tell "reverse back
//! onto the same way" from "continue straight along it" apart — both have
//! `from_way == to_way` — so `*_u_turn` restrictions are tracked separately
//! and checked against whether the candidate edge is the literal reversal
//! (its target is the arriving edge's source), not just a way-id match.

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

/// A lookup table of turn restrictions keyed by `(via_node, from_way[, to_way])`
/// using georoute's dense node and way ids.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TurnRestrictions {
    /// Forbidden `(via_node, from_way, to_way)` triples (`no_*`, excluding
    /// `no_u_turn`).
    no: HashSet<(u32, u32, u32)>,
    /// `(via_node, from_way)` → the single permitted `to_way` (`only_*`,
    /// excluding `only_u_turn`).
    only: HashMap<(u32, u32), u32>,
    /// `(via_node, way)` pairs with a `no_u_turn` restriction: forbids only
    /// the literal reversal, never continuing straight through `via`.
    no_u_turn: HashSet<(u32, u32)>,
    /// `(via_node, way)` pairs with an `only_u_turn` restriction: forbids
    /// every continuation except the literal reversal.
    only_u_turn: HashSet<(u32, u32)>,
}

impl TurnRestrictions {
    pub fn is_empty(&self) -> bool {
        self.no.is_empty()
            && self.only.is_empty()
            && self.no_u_turn.is_empty()
            && self.only_u_turn.is_empty()
    }

    /// Total number of restriction rules (no_ + only_, including u_turn).
    pub fn len(&self) -> usize {
        self.no.len() + self.only.len() + self.no_u_turn.len() + self.only_u_turn.len()
    }

    /// Whether turning from `from_way` to `to_way` through `via` is
    /// forbidden. `is_reversal` must be `true` iff the candidate edge leads
    /// back to the node the arriving edge came from (a literal U-turn, as
    /// opposed to continuing straight along an unsplit way through `via`) —
    /// only relevant when `from_way == to_way`; pass `false` otherwise.
    ///
    /// Hot path — two hash lookups per edge expansion during turn-aware search.
    #[inline]
    pub fn forbids(&self, via: u32, from_way: u32, to_way: u32, is_reversal: bool) -> bool {
        // `only_u_turn`: the reversal is the *only* permitted continuation,
        // so anything else — including a turn onto a genuinely different
        // way — is forbidden, not just the same-way-but-not-reversing case.
        if self.only_u_turn.contains(&(via, from_way)) {
            return !(to_way == from_way && is_reversal);
        }
        // `no_u_turn` only concerns the same-way ambiguity (reverse vs.
        // continue straight); a different to_way is a different maneuver,
        // governed by whatever other restriction (if any) applies to it.
        if from_way == to_way && self.no_u_turn.contains(&(via, from_way)) {
            return is_reversal;
        }
        if self.no.contains(&(via, from_way, to_way)) {
            return true;
        }
        match self.only.get(&(via, from_way)) {
            Some(&allowed) => allowed != to_way,
            None => false,
        }
    }

    pub fn add_no(&mut self, via: u32, from_way: u32, to_way: u32) {
        self.no.insert((via, from_way, to_way));
    }

    pub fn add_only(&mut self, via: u32, from_way: u32, to_way: u32) {
        self.only.insert((via, from_way), to_way);
    }

    /// Register a `no_u_turn` restriction (`from_way == to_way == way`).
    pub fn add_no_u_turn(&mut self, via: u32, way: u32) {
        self.no_u_turn.insert((via, way));
    }

    /// Register an `only_u_turn` restriction (`from_way == to_way == way`).
    pub fn add_only_u_turn(&mut self, via: u32, way: u32) {
        self.only_u_turn.insert((via, way));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_turn_forbids_only_that_transition() {
        let mut r = TurnRestrictions::default();
        r.add_no(5, 10, 20);
        assert!(r.forbids(5, 10, 20, false));
        assert!(!r.forbids(5, 10, 21, false)); // different to_way is fine
        assert!(!r.forbids(6, 10, 20, false)); // different via is fine
    }

    #[test]
    fn only_turn_forbids_all_but_the_named() {
        let mut r = TurnRestrictions::default();
        r.add_only(5, 10, 20); // from way 10 at node 5, only way 20 allowed
        assert!(!r.forbids(5, 10, 20, false)); // permitted
        assert!(r.forbids(5, 10, 21, false)); // everything else forbidden
        assert!(r.forbids(5, 10, 99, false));
        assert!(!r.forbids(5, 11, 21, false)); // a different from_way is unconstrained
    }

    #[test]
    fn no_u_turn_forbids_reversal_but_not_continuing_straight() {
        let mut r = TurnRestrictions::default();
        r.add_no_u_turn(5, 10);
        // Same way both sides of `via`: only the literal reversal is forbidden.
        assert!(r.forbids(5, 10, 10, true));
        assert!(!r.forbids(5, 10, 10, false));
        // A genuinely different to_way is unaffected by the u_turn entry.
        assert!(!r.forbids(5, 10, 20, false));
    }

    #[test]
    fn only_u_turn_forbids_everything_except_reversal() {
        let mut r = TurnRestrictions::default();
        r.add_only_u_turn(5, 10);
        // Only the literal reversal is permitted...
        assert!(!r.forbids(5, 10, 10, true));
        // ...continuing straight along the same way is not, unlike a plain
        // `only(5, 10) = 10` entry which would allow it.
        assert!(r.forbids(5, 10, 10, false));
        // Turning onto a different way is forbidden either way.
        assert!(r.forbids(5, 10, 20, false));
    }
}
