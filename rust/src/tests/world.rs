use crate::tests::{cuboid, dynamic, everywhere, fixed, kinematic, sensor, sphere};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL, COLLIDE_OBJECTS};
use crate::shapes::{self, ModelParts};
use crate::world::{BodyId, BodySpec, Core, Layer, Settings};
use crate::math::{Pose, Rotation, Vector};

const STEP: f32 = 1.0 / 60.0;

fn tag(kind: Kind, index: u32, world: i32) -> Tag {
    Tag { kind, index, collides: COLLIDE_ALL, context: Context::of(world, 0) }
}

fn ground(core: &mut Core, placement: u32) {
    let floor = ModelParts { boxes: vec![(Vector::new(-50.0, -50.0, -1.0), Vector::new(50.0, 50.0, 0.0), 4)], ..ModelParts::default() };
    let piece = Tag { kind: Kind::Map, index: placement, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

    core.add_piece(piece, Pose::IDENTITY, &shapes::static_model(&floor));
}

fn ball(core: &mut Core, index: u32, at: Vector, world: i32) -> BodyId {
    core.add_body(BodySpec { restitution: 0.3, ..dynamic(tag(Kind::Object, index, world), Pose::from_translation(at), vec![sphere(0.5, 0)]) })
}

fn run(core: &mut Core, seconds: f32) {
    for _ in 0..(seconds / STEP) as usize {
        core.step(STEP);
    }
}

fn place(core: &Core, body: BodyId) -> Vector {
    core.pose(body).unwrap().translation
}

fn height(core: &Core, body: BodyId) -> f32 {
    place(core, body).z
}

#[test]
fn a_ball_falls_and_rests_on_the_map() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 5.0), 0);

    run(&mut core, 4.0);

    assert!((height(&core, body) - 0.5).abs() < 0.05, "rests at {}", height(&core, body));
}

#[test]
fn a_placement_added_again_takes_the_place_of_its_earlier_piece() {
    let mut core = Core::new(Settings::default());
    let piece = Tag { kind: Kind::Map, index: 4, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

    ground(&mut core, 4);
    core.add_piece(piece, Pose::from_translation(Vector::new(0.0, 0.0, 5.0)), &[cuboid(Vector::splat(1.0), 2)]);
    core.step(STEP);

    let hits = core.cast_ray_all(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &everywhere(), 8);

    assert_eq!(hits.iter().map(|hit| (hit.point.z.round() as i32, hit.surface)).collect::<Vec<_>>(), vec![(6, 2)]);
}

#[test]
fn a_map_piece_hidden_in_a_world_lets_bodies_of_that_world_fall_through() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 7);
    core.hide_piece(7, vec![2]);

    let kept = ball(&mut core, 1, Vector::new(-5.0, 0.0, 2.0), 1);
    let lost = ball(&mut core, 2, Vector::new(5.0, 0.0, 2.0), 2);

    run(&mut core, 2.0);

    assert!(height(&core, kept) > 0.0);
    assert!(height(&core, lost) < -1.0);
}

#[test]
fn bodies_of_other_worlds_pass_through_each_other() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let below = ball(&mut core, 1, Vector::new(0.0, 0.0, 0.5), 1);
    let above = ball(&mut core, 2, Vector::new(0.0, 0.0, 3.0), 2);

    run(&mut core, 2.0);

    assert!(height(&core, above) < 0.6, "the upper ball rests at {}", height(&core, above));
    assert!((height(&core, below) - 0.5).abs() < 0.05);
}

#[test]
fn a_body_ignoring_objects_lets_them_through() {
    let mut core = Core::new(Settings::default());
    let shelf = Tag { collides: COLLIDE_ALL & !COLLIDE_OBJECTS, ..tag(Kind::Static, 9, 0) };

    core.add_body(fixed(shelf, Pose::from_translation(Vector::new(0.0, 0.0, 1.0)), vec![cuboid(Vector::new(2.0, 2.0, 0.1), 0)]));

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 3.0), 0);

    run(&mut core, 1.0);

    assert!(height(&core, body) < 0.5);
}

#[test]
fn a_first_touch_reports_the_speed_it_hit_with() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 5.5), 0);
    let mut hits = Vec::new();

    for _ in 0..120 {
        core.step(STEP);
        hits.extend(core.events().collisions.iter().filter(|hit| hit.body.tag.kind == Kind::Object).copied());
    }

    let first = hits.first().expect("the ball hit the ground");

    assert_eq!(first.body.id, Some(body));
    assert_eq!(first.other.tag.kind, Kind::Map);
    assert_eq!(first.other.id, None);
    assert!((first.speed - (2.0f32 * 9.81 * 5.0).sqrt()).abs() < 0.5, "hit at {}", first.speed);
    assert!(first.point.z.abs() < 0.1);
}

#[test]
fn a_zone_reports_bodies_entering_and_leaving() {
    let mut core = Core::new(Settings::default());
    let zone = core.add_body(sensor(tag(Kind::Zone, 3, 0), Pose::from_translation(Vector::new(0.0, 0.0, 5.0)), vec![cuboid(Vector::splat(1.0), 0)]));
    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 10.0), 0);
    let mut crossings = Vec::new();

    for _ in 0..120 {
        core.step(STEP);
        crossings.extend(core.events().crossings.iter().map(|crossing| (crossing.zone.tag.index, crossing.body.tag.index, crossing.entered)));
    }

    assert_eq!(crossings, vec![(3, 1, true), (3, 1, false)]);

    core.set_pose(body, Pose::from_translation(Vector::new(0.0, 0.0, 5.0)), true);
    core.step(STEP);

    assert_eq!(core.events().crossings[0].zone.id, Some(zone));
    assert_eq!(core.events().crossings[0].body.id, Some(body));
}

#[test]
fn a_zone_made_around_a_resting_body_sees_it() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);
    ball(&mut core, 1, Vector::new(0.0, 0.0, 0.5), 0);
    run(&mut core, 3.0);
    core.add_body(sensor(tag(Kind::Zone, 3, 0), Pose::from_translation(Vector::new(0.0, 0.0, 0.5)), vec![cuboid(Vector::splat(2.0), 0)]));
    core.step(STEP);

    assert_eq!(core.events().crossings.len(), 1);
}

#[test]
fn an_object_coming_to_rest_reports_its_stop_once() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 1.0), 0);
    let mut stops = Vec::new();

    for _ in 0..600 {
        core.step(STEP);
        stops.extend(core.events().stops.iter().map(|stop| (stop.tag.index, stop.id)));
    }

    assert_eq!(stops, vec![(1, Some(body))]);
}

#[test]
fn a_velocity_given_to_a_resting_body_wakes_it() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 0.5), 0);

    run(&mut core, 5.0);
    assert!(!core.is_awake(body));
    core.set_linear_velocity(body, Vector::new(0.0, 0.0, 5.0), true);
    run(&mut core, 0.2);

    assert!(height(&core, body) > 1.0);
}

#[test]
fn bounces_multiply_their_restitution() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = core.add_body(BodySpec { restitution: 0.8, ..dynamic(tag(Kind::Object, 1, 0), Pose::from_translation(Vector::new(0.0, 0.0, 5.5)), vec![sphere(0.5, 0)]) });
    let mut peak: f32 = 0.0;
    let mut bounced = false;

    for _ in 0..240 {
        core.step(STEP);
        bounced |= core.velocity(body).unwrap().linear.z > 0.0;

        if bounced {
            peak = peak.max(height(&core, body) - 0.5);
        }
    }

    assert!((peak - 5.0 * 0.64).abs() < 0.5, "rose back {peak} metres");
}

#[test]
fn a_fast_small_body_does_not_cross_a_thin_wall() {
    let mut core = Core::new(Settings::default());

    core.add_body(fixed(tag(Kind::Static, 9, 0), Pose::from_translation(Vector::new(5.0, 0.0, 0.0)), vec![cuboid(Vector::new(0.05, 5.0, 5.0), 0)]));

    let bullet = core.add_body(BodySpec { gravity_scale: 0.0, ..dynamic(tag(Kind::Object, 1, 0), Pose::IDENTITY, vec![sphere(0.05, 0)]) });

    core.set_linear_velocity(bullet, Vector::new(300.0, 0.0, 0.0), true);
    run(&mut core, 0.2);

    assert!(place(&core, bullet).x < 5.0);
}

#[test]
fn a_body_kept_upright_is_never_turned_by_a_blow() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let player = core.add_body(BodySpec { layer: Layer::Player, rotates: false, ..dynamic(tag(Kind::Player, 0, 0), Pose::from_translation(Vector::new(0.0, 0.0, 1.0)), vec![cuboid(Vector::new(0.3, 0.3, 0.9), 0)]) });

    let rock = ball(&mut core, 1, Vector::new(0.25, 0.1, 4.0), 0);

    core.set_linear_velocity(rock, Vector::new(0.0, 0.0, -10.0), true);
    run(&mut core, 1.0);

    assert!(core.pose(player).unwrap().rotation.angle_between(Rotation::IDENTITY) < 1e-4);
}

#[test]
fn players_push_objects_but_stand_in_static_shapes() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);
    core.add_body(fixed(tag(Kind::Static, 9, 0), Pose::from_translation(Vector::new(3.0, 0.0, 1.0)), vec![cuboid(Vector::new(0.5, 0.5, 1.0), 0)]));

    let player = core.add_body(BodySpec { layer: Layer::Player, mass: 80.0, gravity_scale: 0.0, rotates: false, ..dynamic(tag(Kind::Player, 0, 0), Pose::from_translation(Vector::new(3.0, 0.0, 1.0)), vec![cuboid(Vector::new(0.3, 0.3, 0.9), 0)]) });
    let crate_body = core.add_body(dynamic(tag(Kind::Object, 1, 0), Pose::from_translation(Vector::new(0.0, 0.0, 0.5)), vec![cuboid(Vector::splat(0.5), 0)]));

    core.set_linear_velocity(player, Vector::new(-2.0, 0.0, 0.0), true);
    run(&mut core, 1.5);

    assert!(place(&core, crate_body).x < -0.5);
}

#[test]
fn a_removed_body_is_gone_and_its_id_does_nothing() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 3.0), 0);

    core.step(STEP);
    core.remove_body(body);
    core.remove_body(body);
    core.set_pose(body, Pose::IDENTITY, true);
    core.apply_impulse(body, Vector::X);
    core.step(STEP);

    let replacement = ball(&mut core, 1, Vector::new(0.0, 0.0, 3.0), 0);

    core.step(STEP);

    assert_ne!(replacement, body);
    assert_eq!(core.pose(body), None);
    assert!(!core.is_awake(body));
    assert_eq!(core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &everywhere()).unwrap().id, Some(replacement));
}

#[test]
fn a_body_moved_to_another_world_meets_that_world() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let below = ball(&mut core, 1, Vector::new(0.0, 0.0, 0.5), 1);
    let above = ball(&mut core, 2, Vector::new(0.0, 0.0, 3.0), 2);

    core.set_tag(above, tag(Kind::Object, 2, 1));
    run(&mut core, 2.0);

    assert!(height(&core, above) > 1.2, "the upper ball rests at {}", height(&core, above));
    assert!((height(&core, below) - 0.5).abs() < 0.05);
}

#[test]
fn a_kinematic_platform_carries_what_rests_on_it() {
    let mut core = Core::new(Settings::default());
    let platform = core.add_body(kinematic(tag(Kind::Static, 9, 0), Pose::IDENTITY, vec![cuboid(Vector::new(2.0, 2.0, 0.1), 0)]));
    let body = core.add_body(BodySpec { friction: 1.0, ..dynamic(tag(Kind::Object, 1, 0), Pose::from_translation(Vector::new(0.0, 0.0, 0.6)), vec![cuboid(Vector::splat(0.5), 0)]) });

    run(&mut core, 1.0);

    for step in 1..=120 {
        core.move_kinematic(platform, Pose::from_translation(Vector::new(0.0, 0.0, step as f32 * 2.0 * STEP)));
        core.step(STEP);
    }

    assert!((height(&core, body) - 4.6).abs() < 0.1, "carried to {}", height(&core, body));
}

#[test]
fn what_rests_on_a_removed_body_falls_at_once() {
    let mut core = Core::new(Settings::default());
    let shelf = core.add_body(fixed(tag(Kind::Static, 9, 0), Pose::from_translation(Vector::new(0.0, 0.0, 5.0)), vec![cuboid(Vector::new(1.0, 1.0, 0.1), 0)]));
    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 5.6), 0);

    run(&mut core, 2.0);
    core.wake_around(shelf);
    core.remove_body(shelf);
    run(&mut core, 0.5);

    assert!(height(&core, body) < 4.5, "still at {}", height(&core, body));
}

#[test]
fn bodies_removed_one_at_a_time_leave_nothing_behind() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 0);

    let bodies: Vec<BodyId> = (0..200).map(|index| ball(&mut core, index, Vector::new(index as f32 * 0.2 - 20.0, 0.0, 0.5), 0)).collect();

    for body in bodies {
        core.remove_body(body);
        core.step(STEP);
    }

    run(&mut core, 2.0);

    assert!(core.awake_bodies().is_empty());
    assert_eq!(core.cast_ray(Vector::new(0.0, 0.0, 5.0), Vector::new(0.0, 0.0, -5.0), &everywhere()).unwrap().tag.kind, Kind::Map);
}

#[test]
fn a_resting_body_moved_to_another_world_falls_through_what_held_it() {
    let mut core = Core::new(Settings::default());
    let block = |core: &mut Core, index: u32, z: f32| core.add_body(dynamic(tag(Kind::Object, index, 0), Pose::from_translation(Vector::new(0.0, 0.0, z)), vec![cuboid(Vector::splat(0.5), 0)]));

    ground(&mut core, 0);
    block(&mut core, 1, 0.5);

    let above = block(&mut core, 2, 1.5);

    run(&mut core, 3.0);
    assert!(height(&core, above) > 1.4, "the stack fell to {}", height(&core, above));

    core.set_tag(above, tag(Kind::Object, 2, 3));
    run(&mut core, 1.0);

    assert!(height(&core, above) < 0.6, "still at {}", height(&core, above));
}

#[test]
fn a_map_piece_hidden_in_the_world_of_what_rests_on_it_lets_it_fall() {
    let mut core = Core::new(Settings::default());

    ground(&mut core, 7);

    let body = ball(&mut core, 1, Vector::new(0.0, 0.0, 0.5), 0);

    run(&mut core, 3.0);
    core.hide_piece(7, vec![0]);
    core.wake_around_piece(7);
    run(&mut core, 1.0);

    assert!(height(&core, body) < -1.0, "still at {}", height(&core, body));
}
