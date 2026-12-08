use super::{engine, floor};
use crate::abi::bodies::*;
use crate::abi::shapes::*;
use crate::abi::step::*;
use crate::abi::*;
use crate::filter::{Kind, COLLIDE_ALL};

const STEP: f32 = 1.0 / 60.0;

fn body(engine: &mut Engine, kind: Kind, index: u32, position: [f32; 3], zone: bool) -> BodyRef {
    let shape = a3d_rust_box_shape(engine, &[1.0, 1.0, 1.0], &[0.0; 3], 0);
    let fields = BodyFields {
        tag: TagFields { kind: kind as u8, index, collides: COLLIDE_ALL, world: 0, interior: 0 },
        motion: if zone { 1 } else { 2 },
        layer: if zone { 0 } else { 1 },
        sensor: zone,
        position,
        rotation: [0.0, 0.0, 0.0, 1.0],
        shape,
        mass: 2.0,
        friction: 0.5,
        restitution: 0.0,
        linear_damping: 0.0,
        angular_damping: 0.0,
        gravity_scale: 1.0,
        ccd: true,
        can_sleep: !zone,
        rotates: true,
    };

    a3d_rust_add_body(engine, &fields)
}

fn step(engine: &mut Engine) -> (Vec<CollisionRecord>, Vec<CrossingRecord>, Vec<SideRecord>) {
    let mut output = EventsOutput::default();

    a3d_rust_step(engine, STEP, &mut output);

    unsafe {
        (
            slice(output.collisions, output.collision_count).to_vec(),
            slice(output.crossings, output.crossing_count).to_vec(),
            slice(output.stops, output.stop_count).to_vec(),
        )
    }
}

fn awake(engine: &mut Engine) -> Vec<SideRecord> {
    let mut output = BodiesOutput::default();

    a3d_rust_awake_bodies(engine, &mut output);

    unsafe { slice(output.bodies, output.count).to_vec() }
}

#[test]
fn a_body_falling_onto_the_map_reports_its_first_touch_and_its_stop() {
    let mut engine = engine();

    floor(&mut engine, 5, 0);

    let falling = body(&mut engine, Kind::Object, 9, [0.0, 0.0, 5.5], false);
    let (mut touches, mut stops) = (Vec::new(), Vec::new());

    for _ in 0..600 {
        let (collisions, _, stopped) = step(&mut engine);

        touches.extend(collisions.into_iter().filter(|touch| touch.body.body == falling));
        stops.extend(stopped);
    }

    let first = touches.first().expect("the body touched the map");

    assert_eq!((first.body.kind, first.body.index), (Kind::Object as u8, 9));
    assert_eq!((first.other.kind, first.other.index, first.other.body), (Kind::Map as u8, 5, BodyRef::NONE));
    assert!((first.speed - (2.0f32 * 9.81 * 5.0).sqrt()).abs() < 0.5, "touched at {}", first.speed);
    assert!(first.point[2].abs() < 0.1);
    assert_eq!(stops, vec![SideRecord { body: falling, kind: Kind::Object as u8, index: 9 }]);
}

#[test]
fn a_body_through_a_zone_reports_entering_and_leaving() {
    let mut engine = engine();
    let zone = body(&mut engine, Kind::Zone, 3, [0.0, 0.0, 5.0], true);
    let falling = body(&mut engine, Kind::Object, 9, [0.0, 0.0, 10.0], false);
    let mut seen = Vec::new();

    for _ in 0..120 {
        seen.extend(step(&mut engine).1.into_iter().map(|crossing| (crossing.zone.body, crossing.zone.index, crossing.body.body, crossing.entered)));
    }

    assert_eq!(seen, vec![(zone, 3, falling, true), (zone, 3, falling, false)]);
}

#[test]
fn the_awake_list_holds_the_moving_bodies_only() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let falling = body(&mut engine, Kind::Object, 9, [0.0, 0.0, 3.0], false);

    step(&mut engine);

    assert_eq!(awake(&mut engine), vec![SideRecord { body: falling, kind: Kind::Object as u8, index: 9 }]);

    for _ in 0..600 {
        step(&mut engine);
    }

    assert!(awake(&mut engine).is_empty());
}

#[test]
fn a_step_with_nothing_happening_reports_nothing() {
    let mut engine = engine();
    let (collisions, crossings, stops) = step(&mut engine);

    assert!(collisions.is_empty() && crossings.is_empty() && stops.is_empty());
}
