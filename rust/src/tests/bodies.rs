use crate::tests::{cuboid, dynamic, fixed};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL, COLLIDE_MAP};
use crate::shapes::{self, ModelParts};
use crate::world::{BodyId, BodySpec, Core, Motion, Settings};
use crate::math::{Pose, Rotation, Vector};

const STEP: f32 = 1.0 / 60.0;

fn tag(kind: Kind, index: u32) -> Tag {
    Tag { kind, index, collides: COLLIDE_ALL, context: Context::of(0, 0) }
}

fn grounded() -> Core {
    let mut core = Core::new(Settings::default());
    let floor = ModelParts { boxes: vec![(Vector::new(-50.0, -50.0, -1.0), Vector::new(50.0, 50.0, 0.0), 4)], ..ModelParts::default() };

    core.add_piece(tag(Kind::Map, 0), Pose::IDENTITY, &shapes::static_model(&floor));
    core
}

fn cube(core: &mut Core, index: u32, at: Vector) -> BodyId {
    core.add_body(BodySpec { mass: 2.0, ..dynamic(tag(Kind::Object, index), Pose::from_translation(at), vec![cuboid(Vector::splat(0.5), 0)]) })
}

fn run(core: &mut Core, seconds: f32) {
    for _ in 0..(seconds / STEP).round() as usize {
        core.step(STEP);
    }
}

fn place(core: &Core, id: BodyId) -> Vector {
    core.pose(id).unwrap().translation
}

#[test]
fn a_body_put_somewhere_else_wakes_only_when_asked() {
    let mut core = grounded();
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    run(&mut core, 4.0);
    core.set_pose(handle, Pose::from_translation(Vector::new(5.0, 0.0, 0.5)), false);

    assert!(!core.is_awake(handle));
    assert_eq!(place(&core, handle), Vector::new(5.0, 0.0, 0.5));

    core.set_pose(handle, Pose::from_translation(Vector::new(5.0, 0.0, 3.0)), true);

    assert!(core.is_awake(handle));
}

#[test]
fn a_static_body_turned_kinematic_moves_to_its_target_and_stays_once_static_again() {
    let mut core = grounded();
    let lift = core.add_body(fixed(tag(Kind::Static, 9), Pose::from_translation(Vector::new(0.0, 0.0, 1.0)), vec![cuboid(Vector::new(1.0, 1.0, 0.1), 0)]));

    core.set_motion(lift, Motion::Kinematic);
    core.move_kinematic(lift, Pose::from_translation(Vector::new(0.0, 0.0, 2.0)));
    core.step(STEP);

    assert_eq!(place(&core, lift), Vector::new(0.0, 0.0, 2.0));

    core.set_motion(lift, Motion::Static);
    core.move_kinematic(lift, Pose::from_translation(Vector::new(0.0, 0.0, 5.0)));
    core.step(STEP);

    assert_eq!(place(&core, lift), Vector::new(0.0, 0.0, 2.0));
    assert!(!core.is_awake(lift));
}

#[test]
fn an_impulse_changes_the_velocity_by_itself_over_the_mass() {
    let mut core = Core::new(Settings { gravity: 0.0, ..Settings::default() });
    let handle = cube(&mut core, 1, Vector::ZERO);

    core.apply_impulse(handle, Vector::new(4.0, 0.0, 0.0));

    assert!((core.velocity(handle).unwrap().linear.x - 2.0).abs() < 1e-5);
}

#[test]
fn a_force_pushes_a_body_for_the_next_step_only() {
    let mut core = Core::new(Settings { gravity: 0.0, ..Settings::default() });
    let handle = cube(&mut core, 1, Vector::ZERO);

    core.add_force(handle, Vector::new(120.0, 0.0, 0.0));
    core.step(STEP);

    assert!((core.velocity(handle).unwrap().linear.x - 1.0).abs() < 1e-4);

    core.step(STEP);

    assert!((core.velocity(handle).unwrap().linear.x - 1.0).abs() < 1e-4);
}

#[test]
fn a_gravity_scale_slows_the_fall() {
    let mut core = Core::new(Settings::default());
    let full = cube(&mut core, 1, Vector::new(0.0, 0.0, 100.0));
    let half = cube(&mut core, 2, Vector::new(5.0, 0.0, 100.0));

    core.set_gravity_scale(half, 0.5);
    run(&mut core, 1.0);

    let fallen = |handle| 100.0 - place(&core, handle).z;

    assert!((fallen(half) / fallen(full) - 0.5).abs() < 0.02);
}

#[test]
fn a_planar_body_keeps_its_height_but_turns() {
    let mut core = Core::new(Settings::default());
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 10.0));

    core.set_planar(handle, true);
    core.set_angular_velocity(handle, Vector::new(0.0, 0.0, 3.0), true);
    run(&mut core, 1.0);

    assert!((place(&core, handle).z - 10.0).abs() < 1e-4);
    assert!(core.pose(handle).unwrap().rotation.angle_between(Rotation::IDENTITY) > 1.0);

    core.set_planar(handle, false);
    run(&mut core, 0.5);

    assert!(place(&core, handle).z < 9.0);
}

#[test]
fn a_body_given_more_friction_slides_a_shorter_way() {
    let mut core = grounded();
    let slippery = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));
    let grippy = cube(&mut core, 2, Vector::new(0.0, 5.0, 0.5));

    core.set_friction(slippery, 0.05);
    core.set_friction(grippy, 1.0);
    core.set_linear_velocity(slippery, Vector::new(5.0, 0.0, 0.0), true);
    core.set_linear_velocity(grippy, Vector::new(5.0, 0.0, 0.0), true);
    run(&mut core, 2.0);

    assert!(place(&core, slippery).x > place(&core, grippy).x + 2.0);
}

#[test]
fn a_body_given_more_bounce_springs_back_higher() {
    let mut core = grounded();
    let bouncy = cube(&mut core, 1, Vector::new(0.0, 0.0, 3.0));
    let dull = cube(&mut core, 2, Vector::new(0.0, 5.0, 3.0));
    let mut peaks = (0.0_f32, 0.0_f32);

    core.set_restitution(bouncy, 0.9);
    core.set_restitution(dull, 0.1);
    run(&mut core, 0.9);

    for _ in 0..60 {
        core.step(STEP);
        peaks = (peaks.0.max(place(&core, bouncy).z), peaks.1.max(place(&core, dull).z));
    }

    assert!(peaks.0 > peaks.1 + 0.5, "springs to {} against {}", peaks.0, peaks.1);
}

#[test]
fn damping_slows_a_body_moving_and_turning_in_the_air() {
    let mut core = Core::new(Settings { gravity: 0.0, ..Settings::default() });
    let handle = cube(&mut core, 1, Vector::ZERO);

    core.set_damping(handle, 2.0, 2.0);
    core.set_linear_velocity(handle, Vector::new(4.0, 0.0, 0.0), true);
    core.set_angular_velocity(handle, Vector::new(0.0, 0.0, 4.0), true);
    run(&mut core, 1.0);

    let velocity = core.velocity(handle).unwrap();

    assert!(velocity.linear.x < 1.0);
    assert!(velocity.angular.z < 1.0);
}

#[test]
fn a_body_put_to_sleep_stops_dead_until_woken() {
    let mut core = Core::new(Settings::default());
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 10.0));

    run(&mut core, 0.5);
    core.sleep(handle);
    run(&mut core, 0.5);

    assert!(!core.is_awake(handle));
    assert_eq!(core.velocity(handle).unwrap().linear, Vector::ZERO);
}

#[test]
fn a_body_knows_its_centre_of_mass() {
    let mut core = Core::new(Settings::default());
    let handle = cube(&mut core, 1, Vector::new(1.0, 2.0, 3.0));

    assert!((core.center_of_mass(handle).unwrap() - Vector::new(1.0, 2.0, 3.0)).length() < 1e-5);
}

#[test]
fn waking_around_a_body_wakes_what_rests_against_it() {
    let mut core = grounded();
    let below = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));
    let above = cube(&mut core, 2, Vector::new(0.0, 0.0, 1.5));
    let far = cube(&mut core, 3, Vector::new(20.0, 0.0, 0.5));

    run(&mut core, 5.0);
    core.wake_around(below);

    assert!(core.is_awake(above));
    assert!(!core.is_awake(far));
}

#[test]
fn a_disabled_map_piece_lets_bodies_fall_and_an_enabled_one_holds_them_again() {
    let mut core = Core::new(Settings::default());
    let floor = ModelParts { boxes: vec![(Vector::new(-50.0, -50.0, -1.0), Vector::new(50.0, 50.0, 0.0), 4)], ..ModelParts::default() };

    core.add_piece(tag(Kind::Map, 0), Pose::IDENTITY, &shapes::static_model(&floor));

    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    core.set_piece_enabled(0, false);
    run(&mut core, 0.5);

    assert!(place(&core, handle).z < 0.0);

    core.set_pose(handle, Pose::from_translation(Vector::new(0.0, 0.0, 3.0)), true);
    core.set_piece_enabled(0, true);
    run(&mut core, 3.0);

    assert!((place(&core, handle).z - 0.5).abs() < 0.05);
}

#[test]
fn waking_around_a_map_piece_wakes_what_rests_on_it() {
    let mut core = Core::new(Settings::default());
    let floor = ModelParts { boxes: vec![(Vector::new(-5.0, -5.0, -1.0), Vector::new(5.0, 5.0, 0.0), 4)], ..ModelParts::default() };

    core.add_piece(tag(Kind::Map, 0), Pose::IDENTITY, &shapes::static_model(&floor));

    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    run(&mut core, 5.0);
    core.wake_around_piece(0);

    assert!(core.is_awake(handle));
}

#[test]
fn a_body_knows_the_box_around_it() {
    let mut core = Core::new(Settings::default());
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 3.0));
    let bounds = core.bounds(handle).unwrap();

    assert!((bounds.low.z - 2.5).abs() < 1e-4);
    assert!((bounds.high.x - 0.5).abs() < 1e-4);
}

#[test]
fn a_body_swept_along_its_motion_stops_short_of_what_it_would_hit() {
    let mut core = grounded();
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 3.0));

    core.add_body(fixed(tag(Kind::Static, 9), Pose::from_translation(Vector::new(5.0, 0.0, 3.0)), vec![cuboid(Vector::new(0.5, 3.0, 3.0), 0)]));
    core.step(STEP);

    let share = core.sweep_body(handle, Vector::new(10.0, 0.0, 0.0));

    assert!((share * 10.0 - 4.0).abs() < 0.02, "free for {}", share * 10.0);
    assert_eq!(core.sweep_body(handle, Vector::new(-10.0, 0.0, 0.0)), 1.0);
    assert_eq!(core.sweep_body(handle, Vector::ZERO), 1.0);
}

#[test]
fn a_body_sliding_along_the_ground_is_not_stopped_by_it() {
    let mut core = grounded();
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    core.step(STEP);

    assert_eq!(core.sweep_body(handle, Vector::new(10.0, 0.0, 0.0)), 1.0);
}

#[test]
fn a_body_sliding_on_a_mesh_still_meets_a_wall_of_the_same_mesh() {
    let mut core = Core::new(Settings::default());
    let room = ModelParts {
        vertices: vec![
            Vector::new(-20.0, -20.0, 0.0),
            Vector::new(20.0, -20.0, 0.0),
            Vector::new(20.0, 20.0, 0.0),
            Vector::new(-20.0, 20.0, 0.0),
            Vector::new(6.0, -20.0, 0.0),
            Vector::new(6.0, 20.0, 0.0),
            Vector::new(6.0, 20.0, 10.0),
            Vector::new(6.0, -20.0, 10.0),
        ],
        triangles: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
        triangle_surfaces: vec![1, 1, 2, 2],
        ..ModelParts::default()
    };

    core.add_piece(tag(Kind::Map, 0), Pose::IDENTITY, &shapes::static_model(&room));

    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    core.step(STEP);

    let share = core.sweep_body(handle, Vector::new(10.0, 0.0, 0.0));

    assert!((share * 10.0 - 5.5).abs() < 0.05, "free for {}", share * 10.0);
}

#[test]
fn a_sweep_passes_what_the_body_does_not_collide_with() {
    let mut core = grounded();
    let handle = core.add_body(BodySpec { mass: 2.0, ..dynamic(Tag { collides: COLLIDE_MAP, ..tag(Kind::Object, 1) }, Pose::from_translation(Vector::new(0.0, 0.0, 3.0)), vec![cuboid(Vector::splat(0.5), 0)]) });

    core.add_body(fixed(tag(Kind::Static, 9), Pose::from_translation(Vector::new(5.0, 0.0, 3.0)), vec![cuboid(Vector::new(0.5, 3.0, 3.0), 0)]));
    core.step(STEP);

    assert_eq!(core.sweep_body(handle, Vector::new(10.0, 0.0, 0.0)), 1.0);
}

#[test]
fn a_velocity_given_without_waking_leaves_a_sleeping_body_asleep() {
    let mut core = grounded();
    let handle = cube(&mut core, 1, Vector::new(0.0, 0.0, 0.5));

    run(&mut core, 4.0);
    core.set_linear_velocity(handle, Vector::ZERO, false);
    core.set_angular_velocity(handle, Vector::ZERO, false);

    assert!(!core.is_awake(handle));

    core.set_linear_velocity(handle, Vector::new(1.0, 0.0, 0.0), true);

    assert!(core.is_awake(handle));
}
