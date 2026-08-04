//! GTFS-Realtime decoding — **optional**, behind the `gtfs-rt` feature.
//!
//! Adds capability, not dependencies: a hand-written Protocol Buffers reader for
//! the small slice of GTFS-RT that affects routing — `TripUpdate`s (per-stop
//! delays, absolute times, skipped stops, and trip cancellations). No `prost`,
//! no `protoc`, no network: the caller supplies the feed bytes (a local `.pb`
//! that something else fetched), keeping georoute offline by default.
//!
//! See <https://gtfs.org/realtime/reference/> for the schema. Only the fields
//! below are read; everything else is skipped.

/// One trip's real-time update.
#[derive(Debug, Clone, Default)]
pub struct TripUpdate {
    pub trip_id: String,
    pub canceled: bool,
    pub stops: Vec<StopTimeUpdate>,
}

/// A real-time adjustment at one stop of a trip.
#[derive(Debug, Clone, Default)]
pub struct StopTimeUpdate {
    pub stop_id: Option<String>,
    pub stop_seq: Option<u32>,
    pub arr_delay: Option<i32>,
    pub dep_delay: Option<i32>,
    pub arr_time: Option<i64>,
    pub dep_time: Option<i64>,
    pub skipped: bool,
}

/// Parse a GTFS-RT `FeedMessage`, returning its trip updates. Malformed input
/// yields whatever parsed cleanly rather than panicking.
pub fn parse_feed(bytes: &[u8]) -> Vec<TripUpdate> {
    let mut out = Vec::new();
    for (field, val) in Fields::new(bytes) {
        // FeedMessage.entity = 2 (repeated FeedEntity).
        if field == 2
            && let Val::Bytes(b) = val
            && let Some(tu) = parse_entity(b)
        {
            out.push(tu);
        }
    }
    out
}

fn parse_entity(b: &[u8]) -> Option<TripUpdate> {
    // FeedEntity.trip_update = 3.
    for (field, val) in Fields::new(b) {
        if field == 3
            && let Val::Bytes(tu) = val
        {
            return Some(parse_trip_update(tu));
        }
    }
    None
}

fn parse_trip_update(b: &[u8]) -> TripUpdate {
    let mut tu = TripUpdate::default();
    for (field, val) in Fields::new(b) {
        match (field, val) {
            // TripUpdate.trip = 1 (TripDescriptor).
            (1, Val::Bytes(d)) => parse_trip_descriptor(d, &mut tu),
            // TripUpdate.stop_time_update = 2 (repeated).
            (2, Val::Bytes(s)) => tu.stops.push(parse_stop_time_update(s)),
            _ => {}
        }
    }
    tu
}

fn parse_trip_descriptor(b: &[u8], tu: &mut TripUpdate) {
    for (field, val) in Fields::new(b) {
        match (field, val) {
            (1, Val::Bytes(id)) => tu.trip_id = String::from_utf8_lossy(id).into_owned(),
            // TripDescriptor.schedule_relationship = 4; CANCELED = 3 per the enum.
            (4, Val::Varint(3)) => tu.canceled = true,
            _ => {}
        }
    }
}

fn parse_stop_time_update(b: &[u8]) -> StopTimeUpdate {
    let mut s = StopTimeUpdate::default();
    for (field, val) in Fields::new(b) {
        match (field, val) {
            (1, Val::Varint(v)) => s.stop_seq = Some(v as u32),
            (4, Val::Bytes(id)) => s.stop_id = Some(String::from_utf8_lossy(id).into_owned()),
            (2, Val::Bytes(ev)) => {
                let (delay, time) = parse_stop_time_event(ev);
                s.arr_delay = delay;
                s.arr_time = time;
            }
            (3, Val::Bytes(ev)) => {
                let (delay, time) = parse_stop_time_event(ev);
                s.dep_delay = delay;
                s.dep_time = time;
            }
            // schedule_relationship = 1 (SKIPPED).
            (5, Val::Varint(1)) => s.skipped = true,
            _ => {}
        }
    }
    s
}

/// StopTimeEvent: `delay` = 1 (int32), `time` = 2 (int64).
fn parse_stop_time_event(b: &[u8]) -> (Option<i32>, Option<i64>) {
    let (mut delay, mut time) = (None, None);
    for (field, val) in Fields::new(b) {
        match (field, val) {
            (1, Val::Varint(v)) => delay = Some(v as i32),
            (2, Val::Varint(v)) => time = Some(v as i64),
            _ => {}
        }
    }
    (delay, time)
}

// --- minimal protobuf wire reader ------------------------------------------

enum Val<'a> {
    Varint(u64),
    Bytes(&'a [u8]),
    Fixed,
}

/// Iterator over the fields of one protobuf message.
struct Fields<'a> {
    b: &'a [u8],
    p: usize,
}

impl<'a> Fields<'a> {
    fn new(b: &'a [u8]) -> Self {
        Fields { b, p: 0 }
    }
    fn varint(&mut self) -> Option<u64> {
        let mut shift = 0u32;
        let mut v = 0u64;
        loop {
            let byte = *self.b.get(self.p)?;
            self.p += 1;
            v |= ((byte & 0x7f) as u64) << shift;
            if byte & 0x80 == 0 {
                return Some(v);
            }
            shift += 7;
            if shift >= 64 {
                return None;
            }
        }
    }
}

impl<'a> Iterator for Fields<'a> {
    type Item = (u64, Val<'a>);
    fn next(&mut self) -> Option<Self::Item> {
        if self.p >= self.b.len() {
            return None;
        }
        let tag = self.varint()?;
        let field = tag >> 3;
        let wire = tag & 7;
        let val = match wire {
            0 => Val::Varint(self.varint()?),
            2 => {
                let len = self.varint()? as usize;
                let end = self.p.checked_add(len)?;
                let slice = self.b.get(self.p..end)?;
                self.p = end;
                Val::Bytes(slice)
            }
            5 => {
                self.p = self.p.checked_add(4)?;
                Val::Fixed
            }
            1 => {
                self.p = self.p.checked_add(8)?;
                Val::Fixed
            }
            _ => return None, // unknown wire type — bail on this message
        };
        Some((field, val))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Minimal protobuf encoders for building test feeds.
    fn varint(v: u64, out: &mut Vec<u8>) {
        let mut v = v;
        loop {
            let mut b = (v & 0x7f) as u8;
            v >>= 7;
            if v != 0 {
                b |= 0x80;
            }
            out.push(b);
            if v == 0 {
                break;
            }
        }
    }
    fn tag(field: u64, wire: u64, out: &mut Vec<u8>) {
        varint((field << 3) | wire, out);
    }
    fn vfield(field: u64, v: u64, out: &mut Vec<u8>) {
        tag(field, 0, out);
        varint(v, out);
    }
    fn bfield(field: u64, payload: &[u8], out: &mut Vec<u8>) {
        tag(field, 2, out);
        varint(payload.len() as u64, out);
        out.extend_from_slice(payload);
    }

    #[test]
    fn decodes_a_delay_update() {
        // departure StopTimeEvent { delay = 120 }
        let mut dep = Vec::new();
        vfield(1, 120, &mut dep);
        // StopTimeUpdate { stop_id="B", departure=dep }
        let mut stu = Vec::new();
        bfield(4, b"B", &mut stu);
        bfield(3, &dep, &mut stu);
        // TripDescriptor { trip_id="T1" }
        let mut td = Vec::new();
        bfield(1, b"T1", &mut td);
        // TripUpdate { trip=td, stop_time_update=stu }
        let mut tu = Vec::new();
        bfield(1, &td, &mut tu);
        bfield(2, &stu, &mut tu);
        // FeedEntity { id="e", trip_update=tu }
        let mut ent = Vec::new();
        bfield(1, b"e", &mut ent);
        bfield(3, &tu, &mut ent);
        // FeedMessage { entity=ent }
        let mut feed = Vec::new();
        bfield(2, &ent, &mut feed);

        let ups = parse_feed(&feed);
        assert_eq!(ups.len(), 1);
        assert_eq!(ups[0].trip_id, "T1");
        assert_eq!(ups[0].stops.len(), 1);
        assert_eq!(ups[0].stops[0].stop_id.as_deref(), Some("B"));
        assert_eq!(ups[0].stops[0].dep_delay, Some(120));
    }

    #[test]
    fn decodes_a_cancellation() {
        let mut td = Vec::new();
        bfield(1, b"T9", &mut td);
        vfield(4, 3, &mut td); // schedule_relationship = CANCELED
        let mut tu = Vec::new();
        bfield(1, &td, &mut tu);
        let mut ent = Vec::new();
        bfield(3, &tu, &mut ent);
        let mut feed = Vec::new();
        bfield(2, &ent, &mut feed);

        let ups = parse_feed(&feed);
        assert_eq!(ups.len(), 1);
        assert!(ups[0].canceled);
        assert_eq!(ups[0].trip_id, "T9");
    }

    #[test]
    fn malformed_input_does_not_panic() {
        assert!(parse_feed(&[0xff, 0xff, 0x07]).is_empty());
        assert!(parse_feed(&[]).is_empty());
    }
}
