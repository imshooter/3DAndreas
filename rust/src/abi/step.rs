use super::bodies::BodyRef;
use super::Engine;
use crate::world::{Collision, Crossing, Side};

/// A body or map piece an event is about: the body, `NONE` for a map piece,
/// its kind and the number the component knows it by, a placement for a map
/// piece.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SideRecord {
    pub body: BodyRef,
    pub kind: u8,
    pub index: u32,
}

impl SideRecord {
    pub(crate) fn of(side: &Side) -> SideRecord {
        SideRecord { body: side.id.map_or(BodyRef::NONE, BodyRef::of), kind: side.tag.kind as u8, index: side.tag.index }
    }
}

/// A first touch, reported once for each side, with the speed the two closed
/// at.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionRecord {
    pub body: SideRecord,
    pub other: SideRecord,
    pub point: [f32; 3],
    pub speed: f32,
}

impl CollisionRecord {
    fn of(collision: &Collision) -> CollisionRecord {
        CollisionRecord { body: SideRecord::of(&collision.body), other: SideRecord::of(&collision.other), point: collision.point.to_array(), speed: collision.speed }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CrossingRecord {
    pub zone: SideRecord,
    pub body: SideRecord,
    pub entered: bool,
}

impl CrossingRecord {
    fn of(crossing: &Crossing) -> CrossingRecord {
        CrossingRecord { zone: SideRecord::of(&crossing.zone), body: SideRecord::of(&crossing.body), entered: crossing.entered }
    }
}

/// What the last step reported, held until the next one.
#[derive(Default)]
pub struct Records {
    collisions: Vec<CollisionRecord>,
    crossings: Vec<CrossingRecord>,
    stops: Vec<SideRecord>,
    awake: Vec<SideRecord>,
}

#[repr(C)]
pub struct EventsOutput {
    pub collisions: *const CollisionRecord,
    pub collision_count: u32,
    pub crossings: *const CrossingRecord,
    pub crossing_count: u32,
    pub stops: *const SideRecord,
    pub stop_count: u32,
}

impl Default for EventsOutput {
    fn default() -> EventsOutput {
        EventsOutput { collisions: std::ptr::null(), collision_count: 0, crossings: std::ptr::null(), crossing_count: 0, stops: std::ptr::null(), stop_count: 0 }
    }
}

#[repr(C)]
pub struct BodiesOutput {
    pub bodies: *const SideRecord,
    pub count: u32,
}

impl Default for BodiesOutput {
    fn default() -> BodiesOutput {
        BodiesOutput { bodies: std::ptr::null(), count: 0 }
    }
}

/// Moves the world on by `elapsed` seconds and gives what happened, which
/// stays readable until the next step.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_step(engine: &mut Engine, elapsed: f32, output: &mut EventsOutput) {
    engine.core.step(elapsed);

    let (events, records) = (engine.core.events(), &mut engine.records);

    records.collisions = events.collisions.iter().map(CollisionRecord::of).collect();
    records.crossings = events.crossings.iter().map(CrossingRecord::of).collect();
    records.stops = events.stops.iter().map(SideRecord::of).collect();

    *output = EventsOutput {
        collisions: records.collisions.as_ptr(),
        collision_count: records.collisions.len() as u32,
        crossings: records.crossings.as_ptr(),
        crossing_count: records.crossings.len() as u32,
        stops: records.stops.as_ptr(),
        stop_count: records.stops.len() as u32,
    };
}

/// The bodies the simulation moves now, readable until the next call.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_awake_bodies(engine: &mut Engine, output: &mut BodiesOutput) {
    engine.records.awake = engine.core.awake_bodies().iter().map(SideRecord::of).collect();

    *output = BodiesOutput { bodies: engine.records.awake.as_ptr(), count: engine.records.awake.len() as u32 };
}
