//! Turn restrictions parsed from OSM `type=restriction` relations.
//!
//! A restriction constrains the transition `from_way → via_node → to_way`:
//!   * `no_*`  (no_left_turn, no_u_turn, …) forbids that specific transition.
//!   * `only_*` (only_left_turn, …) makes that the *only* permitted transition
//!     out of `from_way` at `via_node` — every other turn becomes forbidden.
//!
//! Only single-node `via` restrictions are modeled in v0.2; `via`-way
//! restrictions (rare) are skipped during parsing.

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

/// A lookup table of turn restrictions keyed by `(via_node, from_way[, to_way])`
/// using georoute's dense node and way ids.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TurnRestrictions {
    /// Forbidden `(via_node, from_way, to_way)` triples (`no_*`).
    no: HashSet<(u32, u32, u32)>,
    /// `(via_node, from_way)` → the single permitted `to_way` (`only_*`).
    only: HashMap<(u32, u32), u32>,
}

impl TurnRestrictions {
    pub fn is_empty(&self) -> bool {
        self.no.is_empty() && self.only.is_empty()
    }

    /// Total number of restriction rules (no_ + only_).
    pub fn len(&self) -> usize {
        self.no.len() + self.only.len()
    }

    /// Whether turning from `from_way` to `to_way` through `via` is forbidden.
    ///
    /// Hot path — two hash lookups per edge expansion during turn-aware search.
    #[inline]
    pub fn forbids(&self, via: u32, from_way: u32, to_way: u32) -> bool {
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_turn_forbids_only_that_transition() {
        let mut r = TurnRestrictions::default();
        r.add_no(5, 10, 20);
        assert!(r.forbids(5, 10, 20));
        assert!(!r.forbids(5, 10, 21)); // different to_way is fine
        assert!(!r.forbids(6, 10, 20)); // different via is fine
    }

    #[test]
    fn only_turn_forbids_all_but_the_named() {
        let mut r = TurnRestrictions::default();
        r.add_only(5, 10, 20); // from way 10 at node 5, only way 20 allowed
        assert!(!r.forbids(5, 10, 20)); // permitted
        assert!(r.forbids(5, 10, 21)); // everything else forbidden
        assert!(r.forbids(5, 10, 99));
        assert!(!r.forbids(5, 11, 21)); // a different from_way is unconstrained
    }
}
