//! Shortest-path algorithms over a [`Graph`](crate::graph::Graph).

mod dijkstra;
pub use dijkstra::{Path, dijkstra_path, one_to_all, one_to_all_multi};

mod astar;
pub use astar::astar_path;

mod turn;
pub use turn::turn_aware_path;

mod snap;
pub use snap::{Metric, route_snapped};
