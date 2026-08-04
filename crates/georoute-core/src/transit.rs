//! Public-transport routing from GTFS feeds via **RAPTOR**.
//!
//! RAPTOR (Round-bAsed Public Transit Optimized Router; Delling, Pajor &
//! Werneck, 2012) computes earliest-arrival times across a transit network
//! without building a giant time-expanded graph. It proceeds in rounds: round
//! `k` finds the earliest arrival at every stop using at most `k` trips, by
//! scanning the routes touched in the previous round and then relaxing foot
//! transfers. The round number is exactly the transfer count, so it is
//! naturally multi-criteria (arrival time vs. transfers).
//!
//! Scope (v0.2): a [`Timetable`] is built for one service date (active trips
//! only). Access/egress to stops is by straight-line walking; wiring the street
//! graph for door-to-door legs is a follow-up. Trips are assumed not to
//! overtake within a route (the standard RAPTOR assumption).

use std::collections::HashMap;
use std::path::Path;

use crate::geo::haversine;

/// Sentinel "unreachable / infinity" time in seconds.
pub const INF: i32 = i32::MAX;
const WALK_MPS: f64 = 5_000.0 / 3_600.0; // 5 km/h

/// A route for [`Timetable::from_raw`]: `(stop_sequence, trips)` where each
/// trip lists `(arrival, departure)` seconds per stop in the sequence.
pub type RawRoute = (Vec<u32>, Vec<Vec<(i32, i32)>>);

/// A transit stop.
#[derive(Debug, Clone)]
pub struct Stop {
    pub id: String,
    pub name: String,
    pub lon: f64,
    pub lat: f64,
}

/// How a stop's best arrival was achieved (RAPTOR back-pointer).
#[derive(Debug, Clone, Copy)]
enum Ptr {
    None,
    /// An access/source stop (reached by walking from the origin).
    Source,
    /// Boarded a trip at `board` departing `depart`, alighting here at `arrive`.
    Ride {
        board: u32,
        depart: i32,
        arrive: i32,
    },
    /// Walked here from another stop in `walk_s` seconds.
    Transfer {
        from: u32,
        walk_s: i32,
    },
}

/// One leg of a reconstructed transit itinerary (between stops).
#[derive(Debug, Clone, Copy)]
pub enum StopLeg {
    /// A ride from `board` to `alight`, departing/arriving at the given seconds.
    Ride {
        board: u32,
        alight: u32,
        depart_s: i32,
        arrive_s: i32,
    },
    /// A foot transfer between two stops.
    Transfer { from: u32, to: u32, walk_s: i32 },
}

/// Journey back-pointers from a RAPTOR run, used to reconstruct itineraries.
pub struct Journey {
    ptr: Vec<Ptr>,
}

impl Journey {
    /// Whether `stop` was reached at all.
    pub fn reached(&self, stop: u32) -> bool {
        !matches!(self.ptr[stop as usize], Ptr::None)
    }

    /// Trace the legs from the source stop to `target`, in travel order.
    /// Returns `(source_stop, legs)`; `legs` is empty if `target` is itself a
    /// source. Returns `None` if `target` was not reached.
    pub fn trace(&self, target: u32) -> Option<(u32, Vec<StopLeg>)> {
        if matches!(self.ptr[target as usize], Ptr::None) {
            return None;
        }
        let mut legs = Vec::new();
        let mut cur = target;
        loop {
            match self.ptr[cur as usize] {
                Ptr::Source => break,
                Ptr::None => return None,
                Ptr::Ride {
                    board,
                    depart,
                    arrive,
                } => {
                    legs.push(StopLeg::Ride {
                        board,
                        alight: cur,
                        depart_s: depart,
                        arrive_s: arrive,
                    });
                    cur = board;
                }
                Ptr::Transfer { from, walk_s } => {
                    legs.push(StopLeg::Transfer {
                        from,
                        to: cur,
                        walk_s,
                    });
                    cur = from;
                }
            }
        }
        legs.reverse();
        Some((cur, legs))
    }
}

/// One stop event on a trip: arrival and departure seconds since midnight
/// (values may exceed 86400 for after-midnight service), plus GTFS
/// `pickup_type`/`drop_off_type` (value `1` ⇒ not allowed; every other value,
/// including the common case of the column being absent, allows it).
#[derive(Debug, Clone, Copy)]
struct StopEvent {
    arr: i32,
    dep: i32,
    no_pickup: bool,
    no_dropoff: bool,
}

/// A RAPTOR route: a maximal set of trips sharing the same stop sequence,
/// stored as a row-major `n_trips × n_stops` table sorted by departure time.
struct Route {
    stops: Vec<u32>,
    n_stops: usize,
    /// `events[trip * n_stops + pos]`.
    events: Vec<StopEvent>,
    /// GTFS trip id per trip (parallel to the rows); empty for non-GTFS sources.
    /// Used by real-time updates to target a specific trip.
    #[cfg_attr(not(feature = "gtfs-rt"), allow(dead_code))]
    trip_ids: Vec<String>,
    /// Per-event "vehicle skips this stop" flags (set by real-time updates);
    /// empty ⇒ nothing skipped. Indexed like `events`. Times are left intact so
    /// trips stay sorted and `earliest_trip`'s binary search remains valid.
    skip: Vec<bool>,
}

impl Route {
    fn n_trips(&self) -> usize {
        self.events.len() / self.n_stops
    }
    #[inline]
    fn ev(&self, trip: usize, pos: usize) -> StopEvent {
        self.events[trip * self.n_stops + pos]
    }
    #[cfg(feature = "gtfs-rt")]
    #[inline]
    fn ev_mut(&mut self, trip: usize, pos: usize) -> &mut StopEvent {
        &mut self.events[trip * self.n_stops + pos]
    }
    /// Whether `trip` skips the stop at `pos` (no boarding, no alighting).
    #[inline]
    fn is_skipped(&self, trip: usize, pos: usize) -> bool {
        !self.skip.is_empty() && self.skip[trip * self.n_stops + pos]
    }
    /// Whether `trip` forbids boarding at `pos` (GTFS `pickup_type=1`).
    #[inline]
    fn no_pickup(&self, trip: usize, pos: usize) -> bool {
        self.ev(trip, pos).no_pickup
    }
    /// Whether `trip` forbids alighting at `pos` (GTFS `drop_off_type=1`).
    #[inline]
    fn no_dropoff(&self, trip: usize, pos: usize) -> bool {
        self.ev(trip, pos).no_dropoff
    }
    #[cfg(feature = "gtfs-rt")]
    fn mark_skipped(&mut self, trip: usize, pos: usize) {
        if self.skip.is_empty() {
            self.skip = vec![false; self.events.len()];
        }
        self.skip[trip * self.n_stops + pos] = true;
    }
    /// Re-sort trips by departure at the first stop (restores the boarding
    /// order after real-time edits). Reorders `events` rows and `trip_ids`.
    #[cfg(feature = "gtfs-rt")]
    fn resort(&mut self) {
        let nt = self.n_trips();
        let ns = self.n_stops;
        let mut order: Vec<usize> = (0..nt).collect();
        order.sort_by_key(|&t| self.events[t * ns].dep);
        let mut ev = Vec::with_capacity(self.events.len());
        let mut ids = Vec::with_capacity(nt);
        for &t in &order {
            ev.extend_from_slice(&self.events[t * ns..t * ns + ns]);
            ids.push(std::mem::take(&mut self.trip_ids[t]));
        }
        self.events = ev;
        self.trip_ids = ids;
        if !self.skip.is_empty() {
            let mut sk = Vec::with_capacity(self.skip.len());
            for &t in &order {
                sk.extend_from_slice(&self.skip[t * ns..t * ns + ns]);
            }
            self.skip = sk;
        }
    }
    /// Earliest trip whose departure at `pos` is ≥ `time`, via binary search
    /// (trips are sorted and non-overtaking).
    fn earliest_trip(&self, pos: usize, time: i32) -> Option<usize> {
        let (mut lo, mut hi) = (0usize, self.n_trips());
        while lo < hi {
            let mid = (lo + hi) / 2;
            if self.ev(mid, pos).dep >= time {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        (lo < self.n_trips()).then_some(lo)
    }
}

/// A queryable transit timetable for one service date.
pub struct Timetable {
    pub stops: Vec<Stop>,
    stop_index: HashMap<String, u32>,
    routes: Vec<Route>,
    /// For each stop, the `(route, position)` pairs where it is served.
    stop_routes: Vec<Vec<(u32, u32)>>,
    /// Foot transfers per stop: `(target_stop, walk_seconds)`.
    transfers: Vec<Vec<(u32, i32)>>,
}

impl Timetable {
    pub fn num_stops(&self) -> usize {
        self.stops.len()
    }
    pub fn num_routes(&self) -> usize {
        self.routes.len()
    }
    pub fn num_trips(&self) -> usize {
        self.routes.iter().map(|r| r.n_trips()).sum()
    }
    pub fn stop_id(&self, idx: u32) -> &str {
        &self.stops[idx as usize].id
    }
    pub fn stop_by_id(&self, id: &str) -> Option<u32> {
        self.stop_index.get(id).copied()
    }

    /// Nearest stops to a `[lon, lat]` point within `radius_m`, as
    /// `(stop, walk_seconds)`. Brute force — fine for a single query.
    pub fn stops_near(&self, point: [f64; 2], radius_m: f64) -> Vec<(u32, i32)> {
        self.stops
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let d = haversine(point, [s.lon, s.lat]);
                (d <= radius_m).then(|| (i as u32, (d / WALK_MPS) as i32))
            })
            .collect()
    }

    /// Earliest-arrival RAPTOR query (arrival times only). See
    /// [`Timetable::raptor_journey`] to also recover the itinerary.
    pub fn raptor(&self, sources: &[(u32, i32)], max_rounds: usize, max_arrival: i32) -> Vec<i32> {
        self.raptor_journey(sources, max_rounds, max_arrival).0
    }

    /// Earliest-arrival RAPTOR with **journey pointers** for itinerary
    /// reconstruction. Returns the per-stop arrival times and a [`Journey`]
    /// that can [`trace`](Journey::trace) the legs back to a source stop.
    pub fn raptor_journey(
        &self,
        sources: &[(u32, i32)],
        max_rounds: usize,
        max_arrival: i32,
    ) -> (Vec<i32>, Journey) {
        let n = self.stops.len();
        let mut best = vec![INF; n];
        let mut ptr = vec![Ptr::None; n];
        let mut marked = vec![false; n];
        let mut any = false;
        for &(s, t) in sources {
            if t < best[s as usize] {
                best[s as usize] = t;
                ptr[s as usize] = Ptr::Source;
                marked[s as usize] = true;
                any = true;
            }
        }
        if !any {
            return (best, Journey { ptr });
        }

        for _round in 0..max_rounds {
            let prev = best.clone(); // τ_{k-1}

            let mut queue: HashMap<u32, u32> = HashMap::new();
            for s in 0..n as u32 {
                if !marked[s as usize] {
                    continue;
                }
                for &(r, pos) in &self.stop_routes[s as usize] {
                    queue
                        .entry(r)
                        .and_modify(|p| *p = (*p).min(pos))
                        .or_insert(pos);
                }
                marked[s as usize] = false;
            }

            for (&r, &start) in &queue {
                let route = &self.routes[r as usize];
                let mut trip: Option<usize> = None;
                let mut board_pos = 0usize;
                for pos in start as usize..route.n_stops {
                    let stop = route.stops[pos] as usize;
                    if let Some(t) = trip {
                        let arr = route.ev(t, pos).arr;
                        if arr < best[stop].min(max_arrival)
                            && !route.is_skipped(t, pos)
                            && !route.no_dropoff(t, pos)
                        {
                            best[stop] = arr;
                            ptr[stop] = Ptr::Ride {
                                board: route.stops[board_pos],
                                depart: route.ev(t, board_pos).dep,
                                arrive: arr,
                            };
                            marked[stop] = true;
                        }
                    }
                    let avail = prev[stop];
                    if avail != INF {
                        let board = trip.is_none_or(|t| avail <= route.ev(t, pos).dep);
                        if board && let Some(mut et) = route.earliest_trip(pos, avail) {
                            // A trip that skips this stop (real-time), or
                            // whose GTFS pickup_type forbids boarding here,
                            // cannot be boarded at this position; later trips
                            // depart no earlier, so advance to the next one
                            // that actually allows it.
                            while et < route.n_trips()
                                && (route.is_skipped(et, pos) || route.no_pickup(et, pos))
                            {
                                et += 1;
                            }
                            if et < route.n_trips() && trip.is_none_or(|t| et < t) {
                                trip = Some(et);
                                board_pos = pos;
                            }
                        }
                    }
                }
            }

            let improved: Vec<u32> = (0..n as u32).filter(|&s| marked[s as usize]).collect();
            for s in improved {
                let base = best[s as usize];
                for &(t, w) in &self.transfers[s as usize] {
                    let arr = base.saturating_add(w);
                    if arr < best[t as usize].min(max_arrival) {
                        best[t as usize] = arr;
                        ptr[t as usize] = Ptr::Transfer { from: s, walk_s: w };
                        marked[t as usize] = true;
                    }
                }
            }

            if !marked.iter().any(|&m| m) {
                break;
            }
        }
        (best, Journey { ptr })
    }

    /// Build a timetable directly from stops and grouped routes, bypassing
    /// GTFS. Each route is `(stop_sequence, trips)`; each trip lists `(arr, dep)`
    /// seconds per stop in the sequence. Useful for non-GTFS sources and tests.
    pub fn from_raw(
        stops: Vec<Stop>,
        routes_raw: Vec<RawRoute>,
        transfer_radius_m: f64,
    ) -> Timetable {
        let mut stop_index = HashMap::new();
        for (i, s) in stops.iter().enumerate() {
            stop_index.insert(s.id.clone(), i as u32);
        }
        let mut routes = Vec::new();
        let mut stop_routes = vec![Vec::new(); stops.len()];
        for (seq, trips) in routes_raw {
            let n_stops = seq.len();
            let mut events = Vec::with_capacity(trips.len() * n_stops);
            for t in &trips {
                events.extend(t.iter().map(|&(arr, dep)| StopEvent {
                    arr,
                    dep,
                    no_pickup: false,
                    no_dropoff: false,
                }));
            }
            let r = routes.len() as u32;
            for (pos, &s) in seq.iter().enumerate() {
                stop_routes[s as usize].push((r, pos as u32));
            }
            let trip_ids = vec![String::new(); trips.len()];
            routes.push(Route {
                stops: seq,
                n_stops,
                events,
                trip_ids,
                skip: Vec::new(),
            });
        }
        let transfers = build_transfers(&stops, transfer_radius_m);
        Timetable {
            stops,
            stop_index,
            routes,
            stop_routes,
            transfers,
        }
    }

    /// Build a timetable from a GTFS directory, keeping only trips active on
    /// `date` (a `YYYYMMDD` integer). `transfer_radius_m` controls foot
    /// transfers generated between nearby stops.
    pub fn from_gtfs<P: AsRef<Path>>(
        dir: P,
        date: i32,
        transfer_radius_m: f64,
    ) -> Result<Timetable, GtfsError> {
        let dir = dir.as_ref();
        let stops = read_stops(dir)?;
        let mut stop_index = HashMap::new();
        for (i, s) in stops.iter().enumerate() {
            stop_index.insert(s.id.clone(), i as u32);
        }

        let active_today = active_services(dir, date)?;
        // A service active only on the previous calendar day still
        // contributes trips that spill past midnight onto `date`'s clock
        // (GTFS represents an after-midnight departure as e.g. `25:30:00`
        // under the *previous* day's service_id) — without this, an early
        // morning query silently misses every night-bus/late-service trip.
        let active_yesterday = active_services(dir, prev_day(date))?;
        let trip_service = read_trip_services(dir)?; // trip_id -> service_id
        let frequencies = read_frequencies(dir)?;
        // Gather active trips' stop sequences (frequency-based ones already
        // materialized into concrete per-headway trips by `read_stop_times`).
        let trips = read_stop_times(
            dir,
            &stop_index,
            &trip_service,
            &active_today,
            &active_yesterday,
            &frequencies,
        )?;

        // Group trips with identical stop sequence into RAPTOR routes.
        let mut groups: HashMap<Vec<u32>, Vec<(String, Vec<StopEvent>)>> = HashMap::new();
        for (trip_id, seq, events) in trips {
            groups.entry(seq).or_default().push((trip_id, events));
        }
        let mut routes = Vec::new();
        let mut stop_routes = vec![Vec::new(); stops.len()];
        for (seq, mut trip_list) in groups {
            // Sort trips by departure at the first stop (non-overtaking assumed).
            trip_list.sort_by_key(|t| t.1[0].dep);
            let n_stops = seq.len();
            // An express and a local service sharing a stop pattern (common)
            // can overtake each other; RAPTOR's binary search assumes trips
            // stay in the same order at every stop, so split wherever that's
            // violated instead of silently returning a suboptimal arrival.
            for sub in split_overtaking_groups(&trip_list) {
                let mut events = Vec::with_capacity(sub.len() * n_stops);
                let mut trip_ids = Vec::with_capacity(sub.len());
                for (id, t) in &trip_list[sub] {
                    events.extend_from_slice(t);
                    trip_ids.push(id.clone());
                }
                let r = routes.len() as u32;
                for (pos, &s) in seq.iter().enumerate() {
                    stop_routes[s as usize].push((r, pos as u32));
                }
                routes.push(Route {
                    stops: seq.clone(),
                    n_stops,
                    events,
                    trip_ids,
                    skip: Vec::new(),
                });
            }
        }

        let mut transfers = build_transfers(&stops, transfer_radius_m);
        merge_gtfs_transfers(&mut transfers, &read_gtfs_transfers(dir, &stop_index)?);

        Ok(Timetable {
            stops,
            stop_index,
            routes,
            stop_routes,
            transfers,
        })
    }

    /// Apply a GTFS-Realtime `FeedMessage` (raw protobuf bytes) to this
    /// timetable: per-stop delays (propagated downstream), absolute times, and
    /// trip cancellations. Returns the number of trips updated. Requires the
    /// `gtfs-rt` feature and trips that carry their GTFS `trip_id` (i.e. a
    /// timetable built with [`from_gtfs`](Self::from_gtfs)).
    ///
    /// A delay can make trips overtake within a route: re-sorting by
    /// first-stop departure alone only restores a valid order *there* —
    /// `earliest_trip`'s binary search needs every stop's departures sorted,
    /// and an update targeting stops after the first one can reorder trips
    /// further down the route without touching their order at stop 0. So
    /// after re-sorting, any dirty route is checked for residual overtaking
    /// at later stops and split into maximal non-overtaking sub-routes —
    /// the same discipline [`from_gtfs`](Self::from_gtfs) applies at build
    /// time for express-vs-local services sharing a stop pattern.
    #[cfg(feature = "gtfs-rt")]
    pub fn apply_realtime(&mut self, feed_bytes: &[u8]) -> usize {
        let updates = crate::rt::parse_feed(feed_bytes);
        let mut loc: HashMap<String, (usize, usize)> = HashMap::new();
        for (ri, r) in self.routes.iter().enumerate() {
            for (ti, id) in r.trip_ids.iter().enumerate() {
                if !id.is_empty() {
                    loc.insert(id.clone(), (ri, ti));
                }
            }
        }

        let mut applied = 0;
        let mut dirty: std::collections::HashSet<usize> = Default::default();
        for up in &updates {
            let Some(&(ri, ti)) = loc.get(&up.trip_id) else {
                continue;
            };
            applied += 1;
            dirty.insert(ri);
            let n_stops = self.routes[ri].n_stops;
            if up.canceled {
                for pos in 0..n_stops {
                    let e = self.routes[ri].ev_mut(ti, pos);
                    e.arr = INF;
                    e.dep = INF;
                }
                continue;
            }
            // Pre-copy this route's stop ids to avoid aliasing self while mutating.
            let stop_ids: Vec<String> = self.routes[ri]
                .stops
                .iter()
                .map(|&s| self.stops[s as usize].id.clone())
                .collect();
            let mut cur_delay = 0i32;
            let mut have = false;
            #[allow(clippy::needless_range_loop)] // pos also drives ev_mut / stop_seq
            for pos in 0..n_stops {
                if let Some(u) = up.stops.iter().find(|u| {
                    u.stop_id.as_deref() == Some(stop_ids[pos].as_str())
                        || u.stop_seq == Some(pos as u32 + 1)
                }) {
                    if u.skipped {
                        self.routes[ri].mark_skipped(ti, pos);
                    }
                    let base = self.routes[ri].ev(ti, pos);
                    if let Some(d) = u.dep_delay {
                        cur_delay = d;
                        have = true;
                    } else if let Some(d) = u.arr_delay {
                        cur_delay = d;
                        have = true;
                    } else if let Some(t) = u.dep_time {
                        cur_delay = t as i32 - base.dep;
                        have = true;
                    } else if let Some(t) = u.arr_time {
                        cur_delay = t as i32 - base.arr;
                        have = true;
                    }
                }
                if have {
                    let e = self.routes[ri].ev_mut(ti, pos);
                    e.arr = e.arr.saturating_add(cur_delay);
                    e.dep = e.dep.saturating_add(cur_delay);
                }
            }
        }
        self.resplit_dirty_routes(dirty);
        applied
    }

    /// Re-sort each dirty route by first-stop departure, then split off any
    /// residual overtaking at later stops into its own [`Route`] — see
    /// [`apply_realtime`](Self::apply_realtime)'s doc comment. Every split
    /// shares the original's stop sequence, so `stop_routes` grows an extra
    /// `(new_route, pos)` entry per stop for each split-off route instead of
    /// needing to touch the position values themselves.
    #[cfg(feature = "gtfs-rt")]
    fn resplit_dirty_routes(&mut self, dirty: std::collections::HashSet<usize>) {
        for ri in dirty {
            self.routes[ri].resort();
            let n_stops = self.routes[ri].n_stops;
            let nt = self.routes[ri].n_trips();
            let trip_list: Vec<((), Vec<StopEvent>)> = (0..nt)
                .map(|t| ((), (0..n_stops).map(|p| self.routes[ri].ev(t, p)).collect()))
                .collect();
            let groups = split_overtaking_groups(&trip_list);
            if groups.len() <= 1 {
                continue; // resort() alone already restored a valid order
            }
            let stops = self.routes[ri].stops.clone();
            let has_skip = !self.routes[ri].skip.is_empty();
            let mut split_routes: Vec<Route> = groups
                .into_iter()
                .map(|range| {
                    let mut events = Vec::with_capacity(range.len() * n_stops);
                    let mut trip_ids = Vec::with_capacity(range.len());
                    let mut skip = Vec::new();
                    if has_skip {
                        skip = Vec::with_capacity(range.len() * n_stops);
                    }
                    for t in range {
                        let base = t * n_stops;
                        events.extend_from_slice(&self.routes[ri].events[base..base + n_stops]);
                        trip_ids.push(self.routes[ri].trip_ids[t].clone());
                        if has_skip {
                            skip.extend_from_slice(&self.routes[ri].skip[base..base + n_stops]);
                        }
                    }
                    Route {
                        stops: stops.clone(),
                        n_stops,
                        events,
                        trip_ids,
                        skip,
                    }
                })
                .collect();
            self.routes[ri] = split_routes.remove(0);
            for new_route in split_routes {
                let new_ri = self.routes.len() as u32;
                for (pos, &s) in new_route.stops.iter().enumerate() {
                    self.stop_routes[s as usize].push((new_ri, pos as u32));
                }
                self.routes.push(new_route);
            }
        }
    }
}

/// Foot transfers between stops within `radius_m`, via a uniform grid.
fn build_transfers(stops: &[Stop], radius_m: f64) -> Vec<Vec<(u32, i32)>> {
    let mut transfers = vec![Vec::new(); stops.len()];
    if stops.is_empty() {
        return transfers;
    }
    // ~radius cell in degrees (latitude-based; good enough at city scale).
    let cell = (radius_m / 111_320.0).max(1e-5);
    let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
    let key = |lon: f64, lat: f64| ((lon / cell) as i32, (lat / cell) as i32);
    for (i, s) in stops.iter().enumerate() {
        grid.entry(key(s.lon, s.lat)).or_default().push(i as u32);
    }
    for (i, s) in stops.iter().enumerate() {
        let (gx, gy) = key(s.lon, s.lat);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(cands) = grid.get(&(gx + dx, gy + dy)) {
                    for &j in cands {
                        if j as usize == i {
                            continue;
                        }
                        let o = &stops[j as usize];
                        let d = haversine([s.lon, s.lat], [o.lon, o.lat]);
                        if d <= radius_m {
                            transfers[i].push((j, (d / WALK_MPS) as i32));
                        }
                    }
                }
            }
        }
    }
    transfers
}

/// Merge explicit GTFS `transfers.txt` entries into the radius-generated
/// `transfers`, which knows only geographic proximity — not official minimum
/// connection times or stations where a transfer is impossible.
/// `transfer_type`: `3` = not possible (remove); `2` = requires at least
/// `min_transfer_time` (override/insert with that time); anything else
/// (`0`/`1`, recommended/timed) just ensures the pair exists, in case the
/// radius scan missed it.
fn merge_gtfs_transfers(transfers: &mut [Vec<(u32, i32)>], gtfs: &GtfsTransfers) {
    for &(from, to, transfer_type, min_time) in gtfs {
        let list = &mut transfers[from as usize];
        match transfer_type {
            3 => list.retain(|&(t, _)| t != to),
            2 => {
                let secs = min_time.unwrap_or(0);
                match list.iter_mut().find(|(t, _)| *t == to) {
                    Some(e) => e.1 = secs,
                    None => list.push((to, secs)),
                }
            }
            _ => {
                if !list.iter().any(|(t, _)| *t == to) {
                    list.push((to, min_time.unwrap_or(0)));
                }
            }
        }
    }
}

/// Partition `trip_list` (already sorted by first-stop departure) into
/// maximal runs where no trip overtakes the previous one at any stop.
/// RAPTOR's `earliest_trip` binary search assumes trips within one route
/// stay in the same relative order at every stop; an express service and a
/// local one sharing a stop pattern routinely violate that, so each run
/// becomes its own [`Route`] instead of silently breaking the search.
fn split_overtaking_groups<T>(trip_list: &[(T, Vec<StopEvent>)]) -> Vec<std::ops::Range<usize>> {
    let mut groups = Vec::new();
    if trip_list.is_empty() {
        return groups;
    }
    let mut start = 0;
    for i in 1..trip_list.len() {
        let prev = &trip_list[i - 1].1;
        let cur = &trip_list[i].1;
        let overtakes = prev
            .iter()
            .zip(cur)
            .any(|(p, c)| c.arr < p.arr || c.dep < p.dep);
        if overtakes {
            groups.push(start..i);
            start = i;
        }
    }
    groups.push(start..trip_list.len());
    groups
}

// --- GTFS parsing ----------------------------------------------------------

/// Errors building a [`Timetable`] from GTFS.
#[derive(Debug, thiserror::Error)]
pub enum GtfsError {
    #[error("GTFS CSV error in {0}: {1}")]
    Csv(String, csv::Error),
    #[error("missing required file {0}")]
    Missing(String),
    #[error("{0} missing required column '{1}'")]
    Column(String, String),
}

/// Open a GTFS file and resolve the indices of required columns.
fn open(
    dir: &Path,
    file: &str,
    cols: &[&str],
) -> Result<(csv::Reader<std::fs::File>, Vec<usize>), GtfsError> {
    let path = dir.join(file);
    let mut rdr = csv::ReaderBuilder::new()
        .has_headers(true)
        .flexible(true)
        .from_path(&path)
        .map_err(|_| GtfsError::Missing(file.into()))?;
    let headers = rdr.headers().map_err(|e| GtfsError::Csv(file.into(), e))?;
    // GTFS files sometimes carry a UTF-8 BOM on the first header.
    let idx = cols
        .iter()
        .map(|c| {
            headers
                .iter()
                .position(|h| h.trim_start_matches('\u{feff}').trim() == *c)
                .ok_or_else(|| GtfsError::Column(file.into(), (*c).into()))
        })
        .collect::<Result<Vec<_>, _>>()?;
    Ok((rdr, idx))
}

fn read_stops(dir: &Path) -> Result<Vec<Stop>, GtfsError> {
    let (mut rdr, ix) = open(
        dir,
        "stops.txt",
        &["stop_id", "stop_name", "stop_lat", "stop_lon"],
    )?;
    let mut stops = Vec::new();
    for rec in rdr.records() {
        let rec = rec.map_err(|e| GtfsError::Csv("stops.txt".into(), e))?;
        let (Some(lat), Some(lon)) = (
            rec.get(ix[2]).and_then(|v| v.trim().parse::<f64>().ok()),
            rec.get(ix[3]).and_then(|v| v.trim().parse::<f64>().ok()),
        ) else {
            continue;
        };
        stops.push(Stop {
            id: rec.get(ix[0]).unwrap_or("").to_string(),
            name: rec.get(ix[1]).unwrap_or("").to_string(),
            lon,
            lat,
        });
    }
    Ok(stops)
}

fn read_trip_services(dir: &Path) -> Result<HashMap<String, String>, GtfsError> {
    let (mut rdr, ix) = open(dir, "trips.txt", &["trip_id", "service_id"])?;
    let mut map = HashMap::new();
    for rec in rdr.records() {
        let rec = rec.map_err(|e| GtfsError::Csv("trips.txt".into(), e))?;
        if let (Some(t), Some(s)) = (rec.get(ix[0]), rec.get(ix[1])) {
            map.insert(t.to_string(), s.to_string());
        }
    }
    Ok(map)
}

/// Trips active on `date`, as `(trip_id, stop_sequence, events)` tuples.
type ActiveTrip = (String, Vec<u32>, Vec<StopEvent>);

fn read_stop_times(
    dir: &Path,
    stop_index: &HashMap<String, u32>,
    trip_service: &HashMap<String, String>,
    active_today: &std::collections::HashSet<String>,
    active_yesterday: &std::collections::HashSet<String>,
    frequencies: &FrequencyBlocks,
) -> Result<Vec<ActiveTrip>, GtfsError> {
    let (mut rdr, ix) = open(
        dir,
        "stop_times.txt",
        &[
            "trip_id",
            "arrival_time",
            "departure_time",
            "stop_id",
            "stop_sequence",
        ],
    )?;
    // pickup_type/drop_off_type are optional columns per the GTFS spec — look
    // them up without requiring them (unlike `open`'s mandatory `cols`).
    let headers = rdr
        .headers()
        .map_err(|e| GtfsError::Csv("stop_times.txt".into(), e))?
        .clone();
    let find = |name: &str| {
        headers
            .iter()
            .position(|h| h.trim_start_matches('\u{feff}').trim() == name)
    };
    let pickup_ix = find("pickup_type");
    let dropoff_ix = find("drop_off_type");

    // Accumulate per-trip rows; keep trips whose service is active today
    // outright, and yesterday-active ones provisionally — the latter are
    // pruned per-trip below unless they actually spill past midnight.
    let mut by_trip: HashMap<String, Vec<(i32, u32, StopEvent)>> = HashMap::new();
    for rec in rdr.records() {
        let rec = rec.map_err(|e| GtfsError::Csv("stop_times.txt".into(), e))?;
        let trip = rec.get(ix[0]).unwrap_or("");
        let relevant = trip_service
            .get(trip)
            .is_some_and(|s| active_today.contains(s) || active_yesterday.contains(s));
        if !relevant {
            continue;
        }
        let (Some(arr), Some(dep)) = (
            rec.get(ix[1]).and_then(parse_gtfs_time),
            rec.get(ix[2]).and_then(parse_gtfs_time),
        ) else {
            continue;
        };
        let Some(&stop) = rec.get(ix[3]).and_then(|s| stop_index.get(s)) else {
            continue;
        };
        let seq: i32 = rec
            .get(ix[4])
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(0);
        let no_pickup = pickup_ix
            .and_then(|i| rec.get(i))
            .map(|v| v.trim() == "1")
            .unwrap_or(false);
        let no_dropoff = dropoff_ix
            .and_then(|i| rec.get(i))
            .map(|v| v.trim() == "1")
            .unwrap_or(false);
        by_trip.entry(trip.to_string()).or_default().push((
            seq,
            stop,
            StopEvent {
                arr,
                dep,
                no_pickup,
                no_dropoff,
            },
        ));
    }

    let mut out = Vec::new();
    for (trip, mut rows) in by_trip {
        rows.sort_by_key(|r| r.0); // by stop_sequence
        if rows.len() < 2 {
            continue;
        }
        let is_today = trip_service
            .get(&trip)
            .is_some_and(|s| active_today.contains(s));
        if !is_today {
            // Only active yesterday: this trip counts toward `date` only if
            // it actually spills past midnight (raw GTFS time ≥ 24:00:00).
            // Otherwise it's yesterday's ordinary daytime trip, already
            // covered by querying yesterday's own timetable.
            let spills_over = rows.iter().any(|r| r.2.arr >= 86400 || r.2.dep >= 86400);
            if !spills_over {
                continue;
            }
        }
        let stops: Vec<u32> = rows.iter().map(|r| r.1).collect();
        let template: Vec<StopEvent> = rows.iter().map(|r| r.2).collect();
        // A frequency-based trip is a template: stop_times only fixes the
        // *relative* time between stops, materialized into one real trip per
        // headway slot. Without this, a frequencies.txt-only feed (common in
        // Latin American GTFS) contributes zero actual trips, and RAPTOR
        // silently finds nothing.
        match frequencies.get(&trip) {
            Some(blocks) => {
                let t0 = template[0].dep;
                // Per-trip, not per-block: a trip with two frequency blocks
                // (e.g. an AM and a PM peak, common in real feeds) must not
                // mint the same synthetic id twice.
                let mut n = 0u32;
                for &(start, end, headway) in blocks {
                    let mut departure = start;
                    while departure < end {
                        let offset = departure - t0;
                        let events = template
                            .iter()
                            .map(|e| StopEvent {
                                arr: e.arr + offset,
                                dep: e.dep + offset,
                                ..*e
                            })
                            .collect();
                        out.push((format!("{trip}#{n}"), stops.clone(), events));
                        departure += headway;
                        n += 1;
                    }
                }
            }
            None => out.push((trip, stops, template)),
        }
    }
    Ok(out)
}

/// `(start_s, end_s, headway_s)` blocks per templated trip id.
type FrequencyBlocks = HashMap<String, Vec<(i32, i32, i32)>>;

/// `(start_s, end_s, headway_s)` blocks per templated `trip_id`, from the
/// optional `frequencies.txt`. A missing file is normal (most feeds are
/// schedule-based) and yields no frequency-based trips, not an error.
fn read_frequencies(dir: &Path) -> Result<FrequencyBlocks, GtfsError> {
    let mut out: FrequencyBlocks = HashMap::new();
    let Ok((mut rdr, ix)) = open(
        dir,
        "frequencies.txt",
        &["trip_id", "start_time", "end_time", "headway_secs"],
    ) else {
        return Ok(out);
    };
    for rec in rdr.records() {
        let rec = rec.map_err(|e| GtfsError::Csv("frequencies.txt".into(), e))?;
        let (Some(trip), Some(start), Some(end), Some(headway)) = (
            rec.get(ix[0]),
            rec.get(ix[1]).and_then(parse_gtfs_time),
            rec.get(ix[2]).and_then(parse_gtfs_time),
            rec.get(ix[3]).and_then(|v| v.trim().parse::<i32>().ok()),
        ) else {
            continue;
        };
        if headway > 0 && end > start {
            out.entry(trip.to_string())
                .or_default()
                .push((start, end, headway));
        }
    }
    Ok(out)
}

/// `(from_stop, to_stop, transfer_type, min_transfer_time)` rows.
type GtfsTransfers = Vec<(u32, u32, i32, Option<i32>)>;

/// `(from_stop, to_stop, transfer_type, min_transfer_time)` rows from the
/// optional `transfers.txt`. A missing file leaves the radius-generated
/// transfers untouched.
fn read_gtfs_transfers(
    dir: &Path,
    stop_index: &HashMap<String, u32>,
) -> Result<GtfsTransfers, GtfsError> {
    let mut out = Vec::new();
    let Ok((mut rdr, ix)) = open(
        dir,
        "transfers.txt",
        &["from_stop_id", "to_stop_id", "transfer_type"],
    ) else {
        return Ok(out);
    };
    let headers = rdr
        .headers()
        .map_err(|e| GtfsError::Csv("transfers.txt".into(), e))?
        .clone();
    let min_ix = headers
        .iter()
        .position(|h| h.trim_start_matches('\u{feff}').trim() == "min_transfer_time");
    for rec in rdr.records() {
        let rec = rec.map_err(|e| GtfsError::Csv("transfers.txt".into(), e))?;
        let (Some(&from), Some(&to)) = (
            rec.get(ix[0]).and_then(|s| stop_index.get(s)),
            rec.get(ix[1]).and_then(|s| stop_index.get(s)),
        ) else {
            continue;
        };
        let transfer_type: i32 = rec
            .get(ix[2])
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(0);
        let min_time = min_ix
            .and_then(|i| rec.get(i))
            .and_then(|v| v.trim().parse::<i32>().ok());
        out.push((from, to, transfer_type, min_time));
    }
    Ok(out)
}

/// Parse `"HH:MM:SS"` (hours may exceed 24) into seconds since midnight.
fn parse_gtfs_time(s: &str) -> Option<i32> {
    let mut it = s.trim().split(':');
    let h: i32 = it.next()?.parse().ok()?;
    let m: i32 = it.next()?.parse().ok()?;
    let sec: i32 = it.next()?.parse().ok()?;
    Some(h * 3600 + m * 60 + sec)
}

/// Service ids active on `date` (`YYYYMMDD`), from calendar + calendar_dates.
fn active_services(dir: &Path, date: i32) -> Result<std::collections::HashSet<String>, GtfsError> {
    use std::collections::HashSet;
    let mut active: HashSet<String> = HashSet::new();
    let weekday = weekday_mon0(date); // 0 = Monday … 6 = Sunday

    // calendar.txt (optional if calendar_dates carries everything).
    if let Ok((mut rdr, ix)) = open(
        dir,
        "calendar.txt",
        &[
            "service_id",
            "monday",
            "tuesday",
            "wednesday",
            "thursday",
            "friday",
            "saturday",
            "sunday",
            "start_date",
            "end_date",
        ],
    ) {
        for rec in rdr.records() {
            let rec = rec.map_err(|e| GtfsError::Csv("calendar.txt".into(), e))?;
            let start: i32 = rec
                .get(ix[8])
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0);
            let end: i32 = rec
                .get(ix[9])
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(99999999);
            if date < start || date > end {
                continue;
            }
            let runs = rec
                .get(ix[1 + weekday])
                .map(|v| v.trim() == "1")
                .unwrap_or(false);
            if runs && let Some(s) = rec.get(ix[0]) {
                active.insert(s.to_string());
            }
        }
    }

    // calendar_dates.txt exceptions (1 = added, 2 = removed).
    if let Ok((mut rdr, ix)) = open(
        dir,
        "calendar_dates.txt",
        &["service_id", "date", "exception_type"],
    ) {
        for rec in rdr.records() {
            let rec = rec.map_err(|e| GtfsError::Csv("calendar_dates.txt".into(), e))?;
            let d: i32 = rec
                .get(ix[1])
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0);
            if d != date {
                continue;
            }
            let Some(sid) = rec.get(ix[0]) else { continue };
            match rec.get(ix[2]).map(|v| v.trim()) {
                Some("1") => {
                    active.insert(sid.to_string());
                }
                Some("2") => {
                    active.remove(sid);
                }
                _ => {}
            }
        }
    }

    Ok(active)
}

/// The calendar day before `date` (`YYYYMMDD`), handling month/year
/// boundaries and leap years without a date-library dependency.
fn prev_day(date: i32) -> i32 {
    let (y, m, d) = (date / 10000, (date / 100) % 100, date % 100);
    if d > 1 {
        return y * 10000 + m * 100 + (d - 1);
    }
    let (y, m) = if m > 1 { (y, m - 1) } else { (y - 1, 12) };
    let is_leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let days_in_month = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if is_leap {
                29
            } else {
                28
            }
        }
        _ => unreachable!(),
    };
    y * 10000 + m * 100 + days_in_month
}

/// Day of week for a `YYYYMMDD` date, 0 = Monday … 6 = Sunday (Sakamoto).
fn weekday_mon0(date: i32) -> usize {
    let y = date / 10000;
    let m = (date / 100) % 100;
    let d = date % 100;
    let t = [0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4];
    let y = if m < 3 { y - 1 } else { y };
    // Sakamoto: 0 = Sunday … 6 = Saturday.
    let w = (y + y / 4 - y / 100 + y / 400 + t[(m - 1) as usize] + d) % 7;
    ((w + 6) % 7) as usize // shift so Monday = 0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Minimal protobuf encoders for building GTFS-RT test feeds.
    #[cfg(feature = "gtfs-rt")]
    mod enc {
        pub fn varint(v: u64, o: &mut Vec<u8>) {
            let mut v = v;
            loop {
                let mut b = (v & 0x7f) as u8;
                v >>= 7;
                if v != 0 {
                    b |= 0x80;
                }
                o.push(b);
                if v == 0 {
                    break;
                }
            }
        }
        pub fn vfield(f: u64, v: u64, o: &mut Vec<u8>) {
            varint(f << 3, o);
            varint(v, o);
        }
        pub fn bfield(f: u64, p: &[u8], o: &mut Vec<u8>) {
            varint((f << 3) | 2, o);
            varint(p.len() as u64, o);
            o.extend_from_slice(p);
        }
    }

    fn ev(arr: i32, dep: i32) -> StopEvent {
        StopEvent {
            arr,
            dep,
            no_pickup: false,
            no_dropoff: false,
        }
    }
    fn stop(id: &str, lon: f64, lat: f64) -> Stop {
        Stop {
            id: id.into(),
            name: id.into(),
            lon,
            lat,
        }
    }

    /// Hand-built timetable, bypassing CSV parsing.
    fn make(routes_raw: Vec<(Vec<u32>, Vec<Vec<StopEvent>>)>, stops: Vec<Stop>) -> Timetable {
        let mut stop_index = HashMap::new();
        for (i, s) in stops.iter().enumerate() {
            stop_index.insert(s.id.clone(), i as u32);
        }
        let mut routes = Vec::new();
        let mut stop_routes = vec![Vec::new(); stops.len()];
        for (seq, trips) in routes_raw {
            let n_stops = seq.len();
            let mut events = Vec::new();
            for t in &trips {
                events.extend_from_slice(t);
            }
            let r = routes.len() as u32;
            for (pos, &s) in seq.iter().enumerate() {
                stop_routes[s as usize].push((r, pos as u32));
            }
            let trip_ids = vec![String::new(); trips.len()];
            routes.push(Route {
                stops: seq,
                n_stops,
                events,
                trip_ids,
                skip: Vec::new(),
            });
        }
        let transfers = build_transfers(&stops, 300.0);
        Timetable {
            stops,
            stop_index,
            routes,
            stop_routes,
            transfers,
        }
    }

    #[test]
    fn direct_trip_earliest_arrival() {
        // A→B→C, one trip dep A 08:00, B 08:10, C 08:20.
        let stops = vec![
            stop("A", 0.0, 0.0),
            stop("B", 1.0, 0.0),
            stop("C", 2.0, 0.0),
        ];
        let tt = make(
            vec![(
                vec![0, 1, 2],
                vec![vec![ev(28800, 28800), ev(29400, 29400), ev(30000, 30000)]],
            )],
            stops,
        );
        let arr = tt.raptor(&[(0, 28800)], 4, INF);
        assert_eq!(arr[1], 29400); // B at 08:10
        assert_eq!(arr[2], 30000); // C at 08:20
    }

    #[test]
    fn missing_an_earlier_trip_takes_the_next() {
        // Two trips on A→B: 08:00→08:10 and 08:30→08:40. Departing 08:05 misses
        // the first, catches the second.
        let stops = vec![stop("A", 0.0, 0.0), stop("B", 1.0, 0.0)];
        let tt = make(
            vec![(
                vec![0, 1],
                vec![
                    vec![ev(28800, 28800), ev(29400, 29400)],
                    vec![ev(30600, 30600), ev(31200, 31200)],
                ],
            )],
            stops,
        );
        assert_eq!(tt.raptor(&[(0, 28800)], 2, INF)[1], 29400);
        assert_eq!(tt.raptor(&[(0, 29100)], 2, INF)[1], 31200);
    }

    #[test]
    fn transfer_needs_a_second_round() {
        // Route1 A→B arr 08:10; Route2 B→C dep 08:15 arr 08:25. C needs 2 trips.
        let stops = vec![
            stop("A", 0.0, 0.0),
            stop("B", 1.0, 0.0),
            stop("C", 2.0, 0.0),
        ];
        let tt = make(
            vec![
                (vec![0, 1], vec![vec![ev(28800, 28800), ev(29400, 29400)]]),
                (vec![1, 2], vec![vec![ev(29700, 29700), ev(30300, 30300)]]),
            ],
            stops,
        );
        // One trip only: C unreachable.
        assert_eq!(tt.raptor(&[(0, 28800)], 1, INF)[2], INF);
        // Two trips: C at 08:25.
        assert_eq!(tt.raptor(&[(0, 28800)], 2, INF)[2], 30300);
    }

    #[cfg(feature = "gtfs-rt")]
    #[test]
    fn realtime_delay_shifts_arrival() {
        // A→B→C one trip; tag it "T1" so a real-time delay can target it.
        let stops = vec![
            stop("A", 0.0, 0.0),
            stop("B", 1.0, 0.0),
            stop("C", 2.0, 0.0),
        ];
        let mut tt = make(
            vec![(
                vec![0, 1, 2],
                vec![vec![ev(28800, 28800), ev(29400, 29400), ev(30000, 30000)]],
            )],
            stops,
        );
        tt.routes[0].trip_ids[0] = "T1".into();

        // Without RT: depart A 08:00 ⇒ C at 08:20.
        assert_eq!(tt.raptor(&[(0, 28800)], 2, INF)[2], 30000);

        // Build a feed delaying trip T1 by 180 s from stop B onward.
        let feed = {
            use enc::{bfield as bf, vfield as vf};
            let mut dep = Vec::new();
            vf(1, 180, &mut dep); // delay = 180
            let mut stu = Vec::new();
            bf(4, b"B", &mut stu);
            bf(3, &dep, &mut stu);
            let mut td = Vec::new();
            bf(1, b"T1", &mut td);
            let mut tu = Vec::new();
            bf(1, &td, &mut tu);
            bf(2, &stu, &mut tu);
            let mut ent = Vec::new();
            bf(3, &tu, &mut ent);
            let mut feed = Vec::new();
            bf(2, &ent, &mut feed);
            feed
        };

        let applied = tt.apply_realtime(&feed);
        assert_eq!(applied, 1);
        // Delay propagates from B onward: C now arrives at 08:20 + 180 s.
        assert_eq!(tt.raptor(&[(0, 28800)], 2, INF)[2], 30180);
    }

    #[cfg(feature = "gtfs-rt")]
    #[test]
    fn realtime_skipped_stop_cannot_be_boarded_or_alighted() {
        // Route1 A->B arr 08:10; Route2 B->C dep 08:15 arr 08:25 (as in
        // transfer_needs_a_second_round). Tag the first trip "T1".
        let stops = vec![
            stop("A", 0.0, 0.0),
            stop("B", 1.0, 0.0),
            stop("C", 2.0, 0.0),
        ];
        let mut tt = make(
            vec![
                (vec![0, 1], vec![vec![ev(28800, 28800), ev(29400, 29400)]]),
                (vec![1, 2], vec![vec![ev(29700, 29700), ev(30300, 30300)]]),
            ],
            stops,
        );
        tt.routes[0].trip_ids[0] = "T1".into();

        // Before RT: C reachable in two trips at 08:25.
        assert_eq!(tt.raptor(&[(0, 28800)], 2, INF)[2], 30300);

        // Feed marking T1's arrival at B as SKIPPED (schedule_relationship=1).
        let feed = {
            use enc::{bfield as bf, vfield as vf};
            let mut stu = Vec::new();
            bf(4, b"B", &mut stu);
            vf(5, 1, &mut stu); // schedule_relationship = SKIPPED
            let mut td = Vec::new();
            bf(1, b"T1", &mut td);
            let mut tu = Vec::new();
            bf(1, &td, &mut tu);
            bf(2, &stu, &mut tu);
            let mut ent = Vec::new();
            bf(3, &tu, &mut ent);
            let mut feed = Vec::new();
            bf(2, &ent, &mut feed);
            feed
        };
        let applied = tt.apply_realtime(&feed);
        assert_eq!(applied, 1);

        // B can no longer be alighted from T1, so C becomes unreachable via
        // this (only) connection.
        let arr = tt.raptor(&[(0, 28800)], 2, INF);
        assert_eq!(
            arr[1], INF,
            "B should not be reachable once its stop is skipped"
        );
        assert_eq!(arr[2], INF, "C depends on alighting T1 at B");
    }

    #[cfg(feature = "gtfs-rt")]
    #[test]
    fn realtime_update_past_stop_zero_splits_the_route_instead_of_leaving_it_unsorted() {
        // T1 and T2 share a stop pattern A->B->C, non-overtaking as
        // scheduled: T1 08:00/08:10/08:20, T2 08:05/08:15/08:25 (300s behind
        // throughout) -- one Route, trips ordered [T1, T2].
        let stops = vec![
            stop("A", 0.0, 0.0),
            stop("B", 1.0, 0.0),
            stop("C", 2.0, 0.0),
        ];
        let mut tt = make(
            vec![(
                vec![0, 1, 2],
                vec![
                    vec![ev(28800, 28800), ev(29400, 29400), ev(30000, 30000)], // T1
                    vec![ev(29100, 29100), ev(29700, 29700), ev(30300, 30300)], // T2
                ],
            )],
            stops,
        );
        tt.routes[0].trip_ids[0] = "T1".into();
        tt.routes[0].trip_ids[1] = "T2".into();
        assert_eq!(tt.num_routes(), 1);

        // RT update: T2's departure at B moves to 08:08 (29280), ahead of
        // T1's untouched 08:10 (29400) departure there -- a real overtaking,
        // not just a same-stop-0 reorder. The delay propagates to C too
        // (08:25 -> 29880), same mechanism as `realtime_delay_shifts_arrival`.
        let feed = {
            use enc::{bfield as bf, vfield as vf};
            let mut dep = Vec::new();
            vf(2, 29280, &mut dep); // absolute departure time at B
            let mut stu = Vec::new();
            bf(4, b"B", &mut stu);
            bf(3, &dep, &mut stu);
            let mut td = Vec::new();
            bf(1, b"T2", &mut td);
            let mut tu = Vec::new();
            bf(1, &td, &mut tu);
            bf(2, &stu, &mut tu);
            let mut ent = Vec::new();
            bf(3, &tu, &mut ent);
            let mut feed = Vec::new();
            bf(2, &ent, &mut feed);
            feed
        };
        let applied = tt.apply_realtime(&feed);
        assert_eq!(applied, 1);

        // T2 now genuinely overtakes T1 at B and C: resorting by stop-0
        // departure alone can't fix this (stop 0 is untouched), so the route
        // must split into one non-overtaking Route per trip.
        assert_eq!(tt.num_routes(), 2);

        // A rider arriving at B at 08:15:50 (29350) -- after T2's new 08:08
        // departure but before T1's untouched 08:10 one -- must still be
        // able to board T1 and reach C at 08:20 (30000). Before this fix,
        // the single unsplit route left B's per-trip departures unsorted
        // ([T1=29400, T2=29280]); `earliest_trip`'s binary search over that
        // array incorrectly returned "unreachable" for this exact query
        // time, even though T1 was clearly still boardable.
        let b = tt.stop_by_id("B").unwrap();
        let c = tt.stop_by_id("C").unwrap();
        assert_eq!(tt.raptor(&[(b, 29350)], 1, INF)[c as usize], 30000);
    }

    #[test]
    fn weekday_sakamoto() {
        assert_eq!(weekday_mon0(20260629), 0); // 2026-06-29 is a Monday
        assert_eq!(weekday_mon0(20260628), 6); // Sunday
    }

    #[test]
    fn prev_day_handles_month_year_and_leap_boundaries() {
        assert_eq!(prev_day(20260630), 20260629); // plain
        assert_eq!(prev_day(20260701), 20260630); // month boundary (30-day)
        assert_eq!(prev_day(20260301), 20260228); // Feb boundary, non-leap 2026
        assert_eq!(prev_day(20240301), 20240229); // Feb boundary, leap 2024
        assert_eq!(prev_day(20260101), 20251231); // year boundary
    }

    // --- M5/M6: real GTFS-directory-backed tests ----------------------------

    /// Write a minimal GTFS feed (only the given files) to a fresh temp
    /// directory and return its path. No extra test dependency (e.g.
    /// `tempfile`) needed — a process-id + counter suffix keeps parallel
    /// tests from colliding.
    fn write_gtfs(files: &[(&str, &str)]) -> std::path::PathBuf {
        use std::sync::atomic::{AtomicU32, Ordering};
        static COUNTER: AtomicU32 = AtomicU32::new(0);
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("georoute-test-gtfs-{}-{n}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, content) in files {
            std::fs::write(dir.join(name), content).unwrap();
        }
        dir
    }

    const CALENDAR_ALWAYS: &str = "\
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S1,1,1,1,1,1,1,1,20260101,20261231
";

    #[test]
    fn split_overtaking_groups_splits_only_where_order_actually_breaks() {
        let monotonic = vec![
            ((), vec![ev(0, 0), ev(10, 10)]),
            ((), vec![ev(20, 20), ev(30, 30)]),
        ];
        assert_eq!(split_overtaking_groups(&monotonic), vec![0..2]);

        // Second trip departs later but arrives *earlier* at the 2nd stop.
        let overtaking = vec![
            ((), vec![ev(0, 0), ev(30, 30)]),
            ((), vec![ev(5, 5), ev(20, 20)]),
        ];
        assert_eq!(split_overtaking_groups(&overtaking), vec![0..1, 1..2]);
    }

    #[test]
    fn overtaking_trips_are_split_so_the_faster_one_still_wins() {
        // T1 (local): A 08:00 -> B 08:10 -> C 08:30.
        // T2 (express, departs later, arrives at C first): A 08:05 -> B
        // 08:15 -> C 08:19. Same stop pattern, so without splitting they'd
        // share one Route and RAPTOR's binary search would lock onto T1 at
        // A (the earliest departure), never considering that waiting 5 more
        // minutes for T2 reaches C 11 minutes sooner.
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.005\nC,C,0.0,0.01\n",
            ),
            ("trips.txt", "trip_id,service_id\nT1,S1\nT2,S1\n"),
            ("calendar.txt", CALENDAR_ALWAYS),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n\
                 T1,08:00:00,08:00:00,A,1\nT1,08:10:00,08:10:00,B,2\nT1,08:30:00,08:30:00,C,3\n\
                 T2,08:05:00,08:05:00,A,1\nT2,08:15:00,08:15:00,B,2\nT2,08:19:00,08:19:00,C,3\n",
            ),
        ]);

        let tt = Timetable::from_gtfs(&dir, 20260629, 50.0).unwrap();
        assert_eq!(
            tt.num_routes(),
            2,
            "the overtake must force two separate routes"
        );

        let a = tt.stop_by_id("A").unwrap();
        let c = tt.stop_by_id("C").unwrap();
        let arr = tt.raptor(&[(a, 8 * 3600)], 1, INF);
        assert_eq!(
            arr[c as usize],
            8 * 3600 + 19 * 60,
            "express T2 (08:19) must win, not local T1 (08:30)"
        );
    }

    #[test]
    fn frequencies_txt_materializes_headway_trips() {
        // A single templated trip (relative times starting at 0) running
        // every 10 minutes from 08:00 to 08:30. Without expanding
        // frequencies.txt, this feed would contribute zero actual trips.
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.005\n",
            ),
            ("trips.txt", "trip_id,service_id\nF1,S1\n"),
            ("calendar.txt", CALENDAR_ALWAYS),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n\
                 F1,00:00:00,00:00:00,A,1\nF1,00:05:00,00:05:00,B,2\n",
            ),
            (
                "frequencies.txt",
                "trip_id,start_time,end_time,headway_secs\nF1,08:00:00,08:30:00,600\n",
            ),
        ]);

        let tt = Timetable::from_gtfs(&dir, 20260629, 50.0).unwrap();
        assert_eq!(
            tt.num_trips(),
            3,
            "08:00, 08:10, 08:20 — three departures in [08:00,08:30) at a 600s headway"
        );

        let a = tt.stop_by_id("A").unwrap();
        let b = tt.stop_by_id("B").unwrap();
        // Arriving at A at 08:01 must catch the 08:10 departure (next slot),
        // arriving B at 08:15 (5 min template travel time preserved).
        let arr = tt.raptor(&[(a, 8 * 3600 + 60)], 1, INF);
        assert_eq!(arr[b as usize], 8 * 3600 + 15 * 60);
    }

    #[test]
    fn frequencies_txt_gives_each_materialized_trip_a_unique_id_across_blocks() {
        // Two frequency blocks for the same trip (an AM and a PM peak, common
        // in real feeds): the synthetic id suffix counter must not reset per
        // block, or the second block's departures collide with the first's.
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.005\n",
            ),
            ("trips.txt", "trip_id,service_id\nF1,S1\n"),
            ("calendar.txt", CALENDAR_ALWAYS),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n\
                 F1,00:00:00,00:00:00,A,1\nF1,00:05:00,00:05:00,B,2\n",
            ),
            (
                "frequencies.txt",
                "trip_id,start_time,end_time,headway_secs\n\
                 F1,08:00:00,08:20:00,600\nF1,17:00:00,17:20:00,600\n",
            ),
        ]);

        let tt = Timetable::from_gtfs(&dir, 20260629, 50.0).unwrap();
        assert_eq!(tt.num_trips(), 4, "2 departures per block × 2 blocks");

        let all_ids: Vec<&String> = tt.routes.iter().flat_map(|r| r.trip_ids.iter()).collect();
        let mut unique = all_ids.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(
            unique.len(),
            all_ids.len(),
            "duplicate synthetic trip ids: {all_ids:?}"
        );
    }

    #[test]
    fn after_midnight_trips_from_yesterdays_service_are_included() {
        // S_night runs only on Sunday (2026-06-28). Querying Monday
        // (2026-06-29, per `weekday_sakamoto` above) must still pick up its
        // after-midnight trip N1 (25:00->25:30, i.e. 01:00->01:30 Monday),
        // since that's when it actually operates -- but NOT its ordinary
        // Sunday-daytime trip D1 (08:00->08:10), which belongs to Sunday.
        let sunday_only = "\
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S_night,0,0,0,0,0,0,1,20260101,20261231
";
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.005\n",
            ),
            ("trips.txt", "trip_id,service_id\nN1,S_night\nD1,S_night\n"),
            ("calendar.txt", sunday_only),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n\
                 N1,25:00:00,25:00:00,A,1\nN1,25:30:00,25:30:00,B,2\n\
                 D1,08:00:00,08:00:00,A,1\nD1,08:10:00,08:10:00,B,2\n",
            ),
        ]);

        // Querying Monday: S_night isn't active on Monday itself, but N1
        // spills over from Sunday night, so it must still show up.
        let monday = Timetable::from_gtfs(&dir, 20260629, 50.0).unwrap();
        assert_eq!(
            monday.num_trips(),
            1,
            "only the after-midnight spillover trip, not the Sunday daytime one"
        );
        let a = monday.stop_by_id("A").unwrap();
        let b = monday.stop_by_id("B").unwrap();
        assert_eq!(
            monday.raptor(&[(a, 25 * 3600)], 1, INF)[b as usize],
            25 * 3600 + 30 * 60,
            "01:00 Monday must catch the 25:00 (01:00) departure and arrive 25:30 (01:30)"
        );

        // Querying Sunday itself: both trips are Sunday's, in full.
        let sunday = Timetable::from_gtfs(&dir, 20260628, 50.0).unwrap();
        assert_eq!(sunday.num_trips(), 2);
    }

    #[test]
    fn pickup_and_dropoff_type_are_honored() {
        // A -> B -> C. drop_off_type=1 at B (can't alight there); pickup_type
        // =1 at B too (can't board there either) on the SAME trip.
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.005\nC,C,0.0,0.01\n",
            ),
            ("trips.txt", "trip_id,service_id\nT1,S1\n"),
            ("calendar.txt", CALENDAR_ALWAYS),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence,pickup_type,drop_off_type\n\
                 T1,08:00:00,08:00:00,A,1,0,0\n\
                 T1,08:10:00,08:10:00,B,2,1,1\n\
                 T1,08:20:00,08:20:00,C,3,0,0\n",
            ),
        ]);

        let tt = Timetable::from_gtfs(&dir, 20260629, 50.0).unwrap();
        let a = tt.stop_by_id("A").unwrap();
        let b = tt.stop_by_id("B").unwrap();
        let c = tt.stop_by_id("C").unwrap();

        // Riding through from A: B is unreachable (can't be alighted), but
        // riding past it to C (where drop-off is allowed) still works.
        let arr = tt.raptor(&[(a, 8 * 3600)], 1, INF);
        assert_eq!(
            arr[b as usize], INF,
            "drop_off_type=1 at B must forbid alighting there"
        );
        assert_eq!(
            arr[c as usize],
            8 * 3600 + 20 * 60,
            "riding past the no-drop-off stop must still work"
        );

        // A rider who only reaches B by some other means (simulated by
        // seeding the search there directly) cannot board T1 at B either.
        let arr_from_b = tt.raptor(&[(b, 8 * 3600 + 5 * 60)], 1, INF);
        assert_eq!(
            arr_from_b[c as usize], INF,
            "pickup_type=1 at B must forbid boarding there"
        );
    }

    #[test]
    fn transfers_txt_overrides_and_forbids_radius_generated_pairs() {
        // Two stop pairs close enough for the radius scan to link them by
        // default: A-B (should be forced to a custom 5s min time) and B-C
        // (should be forbidden outright despite being in range).
        let dir = write_gtfs(&[
            (
                "stops.txt",
                "stop_id,stop_name,stop_lat,stop_lon\nA,A,0.0,0.0\nB,B,0.0,0.0005\nC,C,0.0,0.0010\n",
            ),
            ("trips.txt", "trip_id,service_id\n"),
            ("calendar.txt", CALENDAR_ALWAYS),
            (
                "stop_times.txt",
                "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n",
            ),
            (
                "transfers.txt",
                "from_stop_id,to_stop_id,transfer_type,min_transfer_time\nA,B,2,5\nB,C,3,\n",
            ),
        ]);

        let tt = Timetable::from_gtfs(&dir, 20260629, 300.0).unwrap();
        let a = tt.stop_by_id("A").unwrap() as usize;
        let b = tt.stop_by_id("B").unwrap();
        let c = tt.stop_by_id("C").unwrap();

        let a_to_b = tt.transfers[a].iter().find(|&&(t, _)| t == b);
        assert_eq!(
            a_to_b.map(|&(_, w)| w),
            Some(5),
            "transfer_type=2 must override with min_transfer_time"
        );
        assert!(
            tt.transfers[b as usize].iter().all(|&(t, _)| t != c),
            "transfer_type=3 must forbid B->C"
        );
    }
}
