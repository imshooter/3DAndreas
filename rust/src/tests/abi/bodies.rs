use super::{down, engine, floor, near};
use crate::abi::bodies::*;
use crate::abi::shapes::*;
use crate::abi::*;
use crate::filter::{Kind, COLLIDE_ALL};
use crate::water::Water;

const STEP: f32 = 1.0 / 60.0;

fn fields(shape: ShapeRef, position: [f32; 3]) -> BodyFields {
    BodyFields {
        tag: TagFields { kind: Kind::Object as u8, index: 7, collides: COLLIDE_ALL, world: 0, interior: 0 },
        motion: 2,
        layer: 1,
        sensor: false,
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
        can_sleep: true,
        rotates: true,
    }
}

fn cube(engine: &mut Engine, position: [f32; 3]) -> BodyRef {
    let shape = a3d_rust_box_shape(engine, &[1.0, 1.0, 1.0], &[0.0; 3], 0);

    a3d_rust_add_body(engine, &fields(shape, position))
}

fn run(engine: &mut Engine, seconds: f32) {
    for _ in 0..(seconds / STEP).round() as usize {
        engine.core.step(STEP);
    }
}

fn place(engine: &Engine, body: BodyRef) -> [f32; 3] {
    let mut pose = PoseRecord::default();

    assert!(a3d_rust_body_pose(engine, body, &mut pose));
    pose.position
}

fn velocity(engine: &Engine, body: BodyRef) -> ([f32; 3], [f32; 3]) {
    let mut velocity = VelocityRecord::default();

    assert!(a3d_rust_body_velocity(engine, body, &mut velocity));
    (velocity.linear, velocity.angular)
}

#[test]
fn a_body_falls_and_rests_on_the_map() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let body = cube(&mut engine, [0.0, 0.0, 3.0]);

    run(&mut engine, 3.0);

    assert!((place(&engine, body)[2] - 0.5).abs() < 0.05);
    assert!(!a3d_rust_is_awake(&engine, body));
}

#[test]
fn a_body_of_an_unknown_kind_motion_layer_or_shape_is_not_made() {
    let mut engine = engine();
    let shape = a3d_rust_sphere_shape(&mut engine, 1.0, &[0.0; 3], 0);
    let made = |engine: &mut Engine, change: fn(&mut BodyFields)| {
        let mut wrong = fields(shape, [0.0; 3]);

        change(&mut wrong);
        a3d_rust_add_body(engine, &wrong)
    };

    assert_eq!(made(&mut engine, |wrong| wrong.tag.kind = 0), BodyRef::NONE);
    assert_eq!(made(&mut engine, |wrong| wrong.motion = 3), BodyRef::NONE);
    assert_eq!(made(&mut engine, |wrong| wrong.layer = 3), BodyRef::NONE);
    assert_eq!(made(&mut engine, |wrong| wrong.shape = ShapeRef::NONE), BodyRef::NONE);
    assert_ne!(made(&mut engine, |_| {}), BodyRef::NONE);
}

#[test]
fn a_body_put_somewhere_keeps_what_was_not_given() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0; 3]);
    let half = std::f32::consts::FRAC_1_SQRT_2;
    let mut pose = PoseRecord::default();

    a3d_rust_set_body_pose(&mut engine, body, None, Some(&[0.0, 0.0, half, half]), false);
    a3d_rust_set_body_pose(&mut engine, body, Some(&[1.0, 2.0, 3.0]), None, false);
    a3d_rust_body_pose(&engine, body, &mut pose);

    assert_eq!(pose.position, [1.0, 2.0, 3.0]);
    assert!(near(pose.rotation[2], half) && near(pose.rotation[3], half));
}

#[test]
fn a_velocity_given_in_part_keeps_the_other_part() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 50.0]);

    a3d_rust_set_body_velocity(&mut engine, body, Some(&[1.0, 2.0, 3.0]), None, true);
    a3d_rust_set_body_velocity(&mut engine, body, None, Some(&[0.0, 0.0, 4.0]), true);

    assert_eq!(velocity(&engine, body), ([1.0, 2.0, 3.0], [0.0, 0.0, 4.0]));
}

#[test]
fn an_impulse_and_a_force_move_a_body_by_its_mass() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 50.0]);

    a3d_rust_set_gravity_scale(&mut engine, body, 0.0);
    a3d_rust_apply_impulse(&mut engine, body, &[4.0, 0.0, 0.0]);
    a3d_rust_add_force(&mut engine, body, &[0.0, 120.0, 0.0]);
    engine.core.step(STEP);

    let (linear, _) = velocity(&engine, body);

    assert!(near(linear[0], 2.0) && near(linear[1], 1.0) && near(linear[2], 0.0));
}

#[test]
fn a_removed_body_is_gone_and_its_number_does_nothing() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0; 3]);

    a3d_rust_add_force(&mut engine, body, &[1.0; 3]);
    a3d_rust_remove_body(&mut engine, body);
    a3d_rust_remove_body(&mut engine, body);
    engine.core.step(STEP);

    assert!(!a3d_rust_body_pose(&engine, body, &mut PoseRecord::default()));
    assert!(!a3d_rust_is_awake(&engine, body));
}

#[test]
fn every_call_on_no_body_does_nothing_and_finds_nothing() {
    let mut engine = engine();
    let none = BodyRef::NONE;
    let water = Water { level: 10.0, buoyancy: 2.0, linear_drag: 0.5, angular_drag: 0.01 };

    a3d_rust_set_body_pose(&mut engine, none, Some(&[1.0; 3]), None, true);
    a3d_rust_set_body_velocity(&mut engine, none, Some(&[1.0; 3]), Some(&[1.0; 3]), true);
    a3d_rust_set_body_tag(&mut engine, none, &TagFields { kind: Kind::Object as u8, index: 1, collides: COLLIDE_ALL, world: 0, interior: 0 });
    a3d_rust_apply_impulse(&mut engine, none, &[1.0; 3]);
    a3d_rust_add_force(&mut engine, none, &[1.0; 3]);
    a3d_rust_set_body_motion(&mut engine, none, 1);
    a3d_rust_move_kinematic(&mut engine, none, &[1.0; 3], &[0.0, 0.0, 0.0, 1.0]);
    a3d_rust_set_planar(&mut engine, none, true);
    a3d_rust_set_gravity_scale(&mut engine, none, 0.0);
    a3d_rust_set_damping(&mut engine, none, 1.0, 1.0);
    a3d_rust_set_friction(&mut engine, none, 1.0);
    a3d_rust_set_restitution(&mut engine, none, 1.0);
    a3d_rust_wake_body(&mut engine, none);
    a3d_rust_sleep_body(&mut engine, none);
    a3d_rust_wake_around_body(&mut engine, none);
    engine.core.step(STEP);

    assert!(!a3d_rust_body_pose(&engine, none, &mut PoseRecord::default()));
    assert!(!a3d_rust_body_velocity(&engine, none, &mut VelocityRecord::default()));
    assert!(!a3d_rust_float_body(&mut engine, none, &water, STEP));
    assert_eq!(a3d_rust_sweep_body(&engine, none, &[1.0; 3]), 1.0);
}

#[test]
fn a_player_body_stands_in_static_shapes() {
    let mut engine = engine();
    let mut player = fields(a3d_rust_capsule_shape(&mut engine, 0.55, 0.35, 62), [0.5, 0.5, 0.0]);
    let mut wall = fields(a3d_rust_box_shape(&mut engine, &[4.0, 4.0, 4.0], &[0.0; 3], 0), [0.0; 3]);

    player.tag.kind = Kind::Player as u8;
    player.layer = 2;
    player.gravity_scale = 0.0;
    wall.motion = 0;
    wall.layer = 0;
    a3d_rust_add_body(&mut engine, &wall);

    let player = a3d_rust_add_body(&mut engine, &player);

    run(&mut engine, 0.5);

    assert!(near(place(&engine, player)[2], 0.0));
}

#[test]
fn an_unknown_kind_leaves_a_body_as_it_was() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.5, 0.5, 3.0]);

    a3d_rust_set_body_tag(&mut engine, body, &TagFields { kind: 0, index: 9, collides: 0, world: 5, interior: 5 });

    assert_eq!(down(&engine, 0, 0).map(|(kind, index, _)| (kind, index)), Some((Kind::Object, 7)));
}

#[test]
fn a_static_body_made_kinematic_goes_where_it_is_sent() {
    let mut engine = engine();
    let mut lift = fields(a3d_rust_box_shape(&mut engine, &[2.0, 2.0, 0.2], &[0.0; 3], 0), [0.0; 3]);

    lift.motion = 0;
    lift.layer = 0;

    let lift = a3d_rust_add_body(&mut engine, &lift);

    a3d_rust_set_body_motion(&mut engine, lift, 1);
    a3d_rust_move_kinematic(&mut engine, lift, &[0.0, 0.0, 2.0], &[0.0, 0.0, 0.0, 1.0]);
    a3d_rust_set_body_motion(&mut engine, lift, 9);
    engine.core.step(STEP);

    assert_eq!(place(&engine, lift), [0.0, 0.0, 2.0]);

    a3d_rust_set_body_motion(&mut engine, lift, 0);
    a3d_rust_set_body_motion(&mut engine, lift, 2);
    run(&mut engine, 0.5);

    assert!(place(&engine, lift)[2] < 1.0);
}

#[test]
fn a_planar_body_keeps_its_height() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 10.0]);

    a3d_rust_set_planar(&mut engine, body, true);
    run(&mut engine, 1.0);

    assert!(near(place(&engine, body)[2], 10.0));
}

#[test]
fn damping_friction_and_bounce_reach_the_body() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let slider = cube(&mut engine, [0.0, 0.0, 0.5]);
    let spinner = cube(&mut engine, [0.0, 0.0, 30.0]);
    let bouncer = cube(&mut engine, [1.0, 1.0, 3.0]);

    a3d_rust_set_friction(&mut engine, slider, 2.0);
    a3d_rust_set_body_velocity(&mut engine, slider, Some(&[3.0, 0.0, 0.0]), None, true);
    a3d_rust_set_damping(&mut engine, spinner, 0.0, 5.0);
    a3d_rust_set_body_velocity(&mut engine, spinner, None, Some(&[0.0, 0.0, 5.0]), true);
    a3d_rust_set_restitution(&mut engine, bouncer, 1.0);

    let mut rose = false;

    for _ in 0..60 {
        engine.core.step(STEP);
        rose |= velocity(&engine, bouncer).0[2] > 1.0;
    }

    assert!(place(&engine, slider)[0] < 1.5);
    assert!(velocity(&engine, spinner).1[2] < 0.1);
    assert!(rose);
}

#[test]
fn a_body_given_another_world_is_passed_by_rays_of_its_old_one() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.5, 0.5, 3.0]);

    a3d_rust_set_body_tag(&mut engine, body, &TagFields { kind: Kind::Object as u8, index: 7, collides: COLLIDE_ALL, world: 4, interior: 0 });

    assert_eq!(down(&engine, 0, 0), None);
    assert_eq!(down(&engine, 4, 0).map(|(kind, index, _)| (kind, index)), Some((Kind::Object, 7)));
}

#[test]
fn a_body_sleeps_and_wakes_when_told() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 10.0]);

    run(&mut engine, 0.2);
    a3d_rust_sleep_body(&mut engine, body);

    assert!(!a3d_rust_is_awake(&engine, body));

    a3d_rust_wake_body(&mut engine, body);

    assert!(a3d_rust_is_awake(&engine, body));
}

#[test]
fn waking_around_a_body_wakes_what_rests_on_it() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let below = cube(&mut engine, [0.0, 0.0, 0.5]);
    let above = cube(&mut engine, [0.0, 0.0, 1.5]);

    run(&mut engine, 5.0);
    a3d_rust_wake_around_body(&mut engine, below);

    assert!(a3d_rust_is_awake(&engine, above));
}

#[test]
fn a_body_knows_its_centre_of_mass_and_the_box_around_it() {
    let mut engine = engine();
    let body = cube(&mut engine, [1.0, 2.0, 3.0]);
    let (mut centre, mut bounds) = ([0.0; 3], BoundsRecord::default());

    assert!(a3d_rust_body_center_of_mass(&engine, body, &mut centre));
    assert!(a3d_rust_body_bounds(&engine, body, &mut bounds));
    assert!(!a3d_rust_body_bounds(&engine, BodyRef::NONE, &mut bounds));
    assert!(!a3d_rust_body_center_of_mass(&engine, BodyRef::NONE, &mut centre));

    assert_eq!(centre, [1.0, 2.0, 3.0]);
    assert!(near(bounds.low[2], 2.5) && near(bounds.high[0], 1.5));
}

#[test]
fn a_body_swept_toward_a_wall_stops_short_of_it() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 10.0]);
    let mut wall = fields(a3d_rust_box_shape(&mut engine, &[1.0, 6.0, 6.0], &[0.0; 3], 0), [5.0, 0.0, 10.0]);

    wall.motion = 0;
    wall.layer = 0;
    a3d_rust_add_body(&mut engine, &wall);

    assert!(near(a3d_rust_sweep_body(&engine, body, &[10.0, 0.0, 0.0]) * 10.0, 4.0));
}

#[test]
fn a_body_in_water_floats() {
    let mut engine = engine();
    let body = cube(&mut engine, [0.0, 0.0, 0.0]);
    let water = Water { level: 0.0, buoyancy: 2.0, linear_drag: 0.5, angular_drag: 0.01 };

    assert!(a3d_rust_float_body(&mut engine, body, &water, STEP));
    assert!(!a3d_rust_float_body(&mut engine, body, &Water { level: -5.0, ..water }, STEP));
}
