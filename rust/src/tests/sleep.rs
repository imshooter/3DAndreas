use crate::tests::{cuboid, dynamic};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};
use crate::world::{BodyId, Core, Settings};
use crate::math::{Pose, Vector};

const STEP: f32 = 1.0 / 60.0;

/// A body where nothing pulls it, so only what a test does moves it.
fn floating(half: Vector) -> (Core, BodyId) {
    let mut core = Core::new(Settings { gravity: 0.0, ..Settings::default() });
    let tag = Tag { kind: Kind::Object, index: 1, collides: COLLIDE_ALL, context: Context::of(0, 0) };
    let body = core.add_body(dynamic(tag, Pose::IDENTITY, vec![cuboid(half, 0)]));

    (core, body)
}

fn run(core: &mut Core, seconds: f32) {
    for _ in 0..(seconds / STEP).round() as usize {
        core.step(STEP);
    }
}

#[test]
fn a_body_rattling_in_place_falls_asleep() {
    let (mut core, body) = floating(Vector::splat(0.2));

    for step in 0..60 {
        let speed = if step % 2 == 0 { 0.3 } else { -0.3 };

        core.set_linear_velocity(body, Vector::new(speed, 0.0, 0.0), false);
        core.step(STEP);
    }

    assert!(!core.is_awake(body));
}

#[test]
fn a_body_creeping_slower_than_the_sleep_speed_falls_asleep() {
    let (mut core, body) = floating(Vector::splat(0.2));

    core.set_linear_velocity(body, Vector::new(0.045, 0.0, 0.0), true);
    run(&mut core, 1.5);

    assert!(!core.is_awake(body));
}

#[test]
fn a_body_drifting_further_than_the_sleep_reach_stays_awake() {
    let (mut core, body) = floating(Vector::splat(0.2));

    core.set_linear_velocity(body, Vector::new(0.1, 0.0, 0.0), true);
    run(&mut core, 2.0);

    assert!(core.is_awake(body));
}

#[test]
fn a_bar_turning_about_its_centre_stays_awake_while_its_ends_wander() {
    let bars = [
        (Vector::new(1.0, 0.2, 0.1), Vector::Z),
        (Vector::new(1.0, 0.1, 0.2), Vector::Z),
        (Vector::new(0.2, 1.0, 0.1), Vector::Z),
        (Vector::new(0.1, 1.0, 0.2), Vector::Z),
        (Vector::new(0.2, 0.1, 1.0), Vector::X),
    ];

    for (half, axis) in bars {
        let (mut core, body) = floating(half);

        core.set_angular_velocity(body, axis * 0.1, true);
        run(&mut core, 2.0);

        assert!(core.is_awake(body), "a bar of half size {half} turning about {axis} fell asleep");
    }
}
