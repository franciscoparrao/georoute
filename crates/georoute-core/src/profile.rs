//! Routing profiles: map OSM `highway` tags to traversal speeds and access
//! rules. A profile turns raw road geometry into a weighted, directed graph.

/// A routing profile decides which ways are traversable and how fast.
#[derive(Debug, Clone)]
pub struct Profile {
    pub name: String,
    /// Whether `oneway` restrictions are honored (true for cars, false on foot).
    pub respect_oneway: bool,
    /// Whether this profile is motorized traffic — decides which OSM access
    /// tag hierarchy applies (`motor_vehicle`/`vehicle` vs `foot`).
    pub motorized: bool,
    /// Speed in km/h per `highway` value. Absent value ⇒ not traversable.
    speeds: Vec<(&'static str, f64)>,
}

impl Profile {
    /// Speed in km/h for a given `highway` value, or `None` if this profile
    /// cannot traverse it.
    pub fn speed_kmh(&self, highway: &str) -> Option<f64> {
        self.speeds
            .iter()
            .find(|(k, _)| *k == highway)
            .map(|(_, v)| *v)
    }

    /// Build a profile by name. Supported: `car`, `car-osrm`, `foot`/`walk`.
    pub fn by_name(name: &str) -> Option<Profile> {
        match name.to_ascii_lowercase().as_str() {
            "car" | "driving" | "auto" => Some(Self::car()),
            "car-osrm" | "car_osrm" | "osrm" => Some(Self::car_osrm()),
            "foot" | "walk" | "walking" | "pedestrian" | "caminata" => Some(Self::foot()),
            _ => None,
        }
    }

    /// Motorized profile. Speeds are sensible free-flow defaults (km/h); a
    /// `maxspeed` tag on the way overrides these when present and parseable.
    pub fn car() -> Profile {
        Profile {
            name: "car".into(),
            respect_oneway: true,
            motorized: true,
            speeds: vec![
                ("motorway", 110.0),
                ("motorway_link", 70.0),
                ("trunk", 90.0),
                ("trunk_link", 60.0),
                ("primary", 80.0),
                ("primary_link", 50.0),
                ("secondary", 65.0),
                ("secondary_link", 45.0),
                ("tertiary", 50.0),
                ("tertiary_link", 40.0),
                ("unclassified", 40.0),
                ("residential", 30.0),
                ("living_street", 10.0),
                ("service", 20.0),
                ("road", 30.0),
            ],
        }
    }

    /// Motorized profile using OSRM's stock `car.lua` speed table verbatim.
    ///
    /// Exists so the *speed profile* can be treated as an experimental factor
    /// rather than as ground truth. Any network-routed accessibility result
    /// rests on an assumed speed per road class exactly as a straight-line
    /// proxy rests on a single assumed constant — the difference is a vector of
    /// assumptions instead of a scalar one, not the absence of assumptions.
    /// Re-running an analysis under both profiles measures how much of the
    /// result is the network and how much is the profile.
    ///
    /// The two tables are not a uniform rescaling of one another
    /// (`unclassified` differs by 1.6×, `living_street` not at all), so
    /// swapping them is a genuine perturbation and not equivalent to shifting a
    /// catchment threshold.
    pub fn car_osrm() -> Profile {
        Profile {
            name: "car-osrm".into(),
            respect_oneway: true,
            motorized: true,
            speeds: vec![
                ("motorway", 90.0),
                ("motorway_link", 45.0),
                ("trunk", 85.0),
                ("trunk_link", 40.0),
                ("primary", 65.0),
                ("primary_link", 30.0),
                ("secondary", 55.0),
                ("secondary_link", 25.0),
                ("tertiary", 40.0),
                ("tertiary_link", 20.0),
                ("unclassified", 25.0),
                ("residential", 25.0),
                ("living_street", 10.0),
                ("service", 15.0),
                ("road", 25.0),
            ],
        }
    }

    /// Pedestrian profile. Uniform 5 km/h on walkable ways; motorways and trunk
    /// roads (where pedestrians are forbidden) are excluded.
    pub fn foot() -> Profile {
        let walk = 5.0;
        Profile {
            name: "foot".into(),
            respect_oneway: false,
            motorized: false,
            speeds: vec![
                ("primary", walk),
                ("primary_link", walk),
                ("secondary", walk),
                ("secondary_link", walk),
                ("tertiary", walk),
                ("tertiary_link", walk),
                ("unclassified", walk),
                ("residential", walk),
                ("living_street", walk),
                ("service", walk),
                ("road", walk),
                ("pedestrian", walk),
                ("footway", walk),
                ("path", walk),
                ("track", walk),
                ("cycleway", walk),
                ("steps", 2.0),
            ],
        }
    }
}
