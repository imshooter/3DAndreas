use crate::tests::{cuboid, dynamic};
use super::{down, engine, floor, near, started};
use crate::abi::map::*;
use crate::abi::shapes::*;
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};
use crate::math::{Pose, Vector};

#[test]
fn a_map_piece_stands_where_it_is_placed() {
    let mut engine = engine();

    assert!(floor(&mut engine, 3, 0));
    assert_eq!(down(&engine, 0, 0), Some((Kind::Map, 3, 0.0)));
}

#[test]
fn a_map_piece_turned_by_its_rotation_stands_turned() {
    let mut engine = engine();
    let wall = a3d_rust_box_shape(&mut engine, &[10.0, 2.0, 2.0], &[0.0; 3], 4);
    let half = std::f32::consts::FRAC_1_SQRT_2;

    a3d_rust_add_piece(&mut engine, 1, wall, &[0.0; 3], &[0.0, half, 0.0, half], 0);

    assert!(near(down(&engine, 0, 0).unwrap().2, 5.0));
}

#[test]
fn a_rotation_of_no_length_leaves_a_map_piece_unturned() {
    let mut engine = engine();
    let wall = a3d_rust_box_shape(&mut engine, &[10.0, 2.0, 2.0], &[0.0; 3], 4);

    a3d_rust_add_piece(&mut engine, 1, wall, &[0.0; 3], &[0.0; 4], 0);

    assert!(near(down(&engine, 0, 0).unwrap().2, 1.0));
}

#[test]
fn a_map_piece_of_a_missing_shape_is_not_placed() {
    let mut engine = engine();

    assert!(!a3d_rust_add_piece(&mut engine, 1, ShapeRef::NONE, &[0.0; 3], &[0.0, 0.0, 0.0, 1.0], 0));
    assert_eq!(down(&engine, 0, 0), None);
}

#[test]
fn a_map_piece_hidden_in_a_world_is_passed_there_only() {
    let mut engine = engine();
    let worlds = [5, 7];

    floor(&mut engine, 3, 0);
    unsafe { a3d_rust_hide_piece(&mut engine, 3, worlds.as_ptr(), 2) };

    assert_eq!(down(&engine, 5, 0), None);
    assert_eq!(down(&engine, 7, 0), None);
    assert!(down(&engine, 6, 0).is_some());

    unsafe { a3d_rust_hide_piece(&mut engine, 3, std::ptr::null(), 0) };

    assert!(down(&engine, 5, 0).is_some());
}

#[test]
fn a_map_piece_taken_out_is_passed_until_it_is_put_back() {
    let mut engine = engine();

    floor(&mut engine, 3, 0);
    a3d_rust_set_piece_enabled(&mut engine, 3, false);

    assert_eq!(down(&engine, 0, 0), None);

    a3d_rust_set_piece_enabled(&mut engine, 3, true);

    assert!(down(&engine, 0, 0).is_some());
}

#[test]
fn a_colandreas_map_stands_in_every_interior() {
    let mut plain = engine();
    let mut colandreas = started(true);

    floor(&mut plain, 3, 2);
    floor(&mut colandreas, 3, 2);

    assert_eq!(down(&plain, 0, 4), None);
    assert!(down(&colandreas, 0, 4).is_some());
}

#[test]
fn waking_around_a_map_piece_wakes_what_rests_on_it() {
    let mut engine = engine();

    floor(&mut engine, 3, 0);

    let tag = Tag { kind: Kind::Object, index: 1, collides: COLLIDE_ALL, context: Context::of(0, 0) };
    let resting = engine.core.add_body(dynamic(tag, Pose::from_translation(Vector::new(0.0, 0.0, 0.5)), vec![cuboid(Vector::splat(0.5), 0)]));

    for _ in 0..300 {
        engine.core.step(1.0 / 60.0);
    }

    assert!(!engine.core.is_awake(resting));

    a3d_rust_wake_around_piece(&mut engine, 99);

    assert!(!engine.core.is_awake(resting));

    a3d_rust_wake_around_piece(&mut engine, 3);

    assert!(engine.core.is_awake(resting));
}
