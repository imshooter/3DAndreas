use super::{engine, near};
use crate::abi::shapes::*;
use crate::abi::*;

fn volume(engine: &Engine, shape: ShapeRef) -> f32 {
    a3d_rust_measure_shape(engine, shape).volume
}

fn reach(engine: &Engine, shape: ShapeRef) -> f32 {
    a3d_rust_measure_shape(engine, shape).reach
}

fn model(spheres: &[SphereFields], boxes: &[BoxFields], vertices: &[[f32; 3]], triangles: &[[u32; 3]], surfaces: &[u8]) -> ModelFields {
    ModelFields {
        spheres: spheres.as_ptr(),
        sphere_count: spheres.len() as u32,
        boxes: boxes.as_ptr(),
        box_count: boxes.len() as u32,
        vertices: vertices.as_ptr(),
        vertex_count: vertices.len() as u32,
        triangles: triangles.as_ptr(),
        triangle_surfaces: surfaces.as_ptr(),
        triangle_count: triangles.len() as u32,
    }
}

const SQUARE: [[f32; 3]; 4] = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 4.0, 0.0], [0.0, 4.0, 0.0]];

#[test]
fn an_engine_stops_and_a_missing_one_stops_without_harm() {
    unsafe {
        a3d_rust_stop(Box::into_raw(engine()));
        a3d_rust_stop(std::ptr::null_mut());
    }
}

#[test]
fn a_box_shape_holds_its_volume_and_reaches_its_corner() {
    let mut engine = engine();
    let shape = a3d_rust_box_shape(&mut engine, &[2.0, 4.0, 4.0], &[0.0; 3], 3);

    assert!(near(volume(&engine, shape), 32.0));
    assert!(near(reach(&engine, shape), 3.0));
}

#[test]
fn round_shapes_hold_their_volumes() {
    let mut engine = engine();
    let ball = a3d_rust_sphere_shape(&mut engine, 1.0, &[0.0, 0.0, 5.0], 0);
    let drum = a3d_rust_cylinder_shape(&mut engine, 1.0, 1.0, 2, &[0.0; 3], 0);
    let pill = a3d_rust_capsule_shape(&mut engine, 1.0, 1.0, 0);
    let pi = std::f32::consts::PI;

    assert!(near(volume(&engine, ball), 4.0 / 3.0 * pi));
    assert!(near(volume(&engine, drum), 2.0 * pi));
    assert!(near(volume(&engine, pill), 2.0 * pi + 4.0 / 3.0 * pi));
    assert_eq!(a3d_rust_cylinder_shape(&mut engine, 1.0, 1.0, 3, &[0.0; 3], 0), ShapeRef::NONE);

    for axis in 0..3 {
        let standing = a3d_rust_cylinder_shape(&mut engine, 2.0, 1.0, axis, &[0.0; 3], 0);

        assert!(near(reach(&engine, standing), 6.0f32.sqrt()));
    }
}

#[test]
fn a_map_model_of_a_box_and_triangles_becomes_one_shape_with_the_box_volume() {
    let mut engine = engine();
    let boxes = [BoxFields { low: [0.0; 3], high: [2.0, 1.0, 3.0], surface: 4 }];
    let fields = model(&[], &boxes, &SQUARE, &[[0, 1, 2], [0, 2, 3]], &[5, 6]);
    let shape = unsafe { a3d_rust_static_model_shape(&mut engine, &fields) };

    assert_ne!(shape, ShapeRef::NONE);
    assert!(near(volume(&engine, shape), 6.0));
}

#[test]
fn a_moving_model_is_the_hull_of_its_points() {
    let mut engine = engine();
    let spheres = [SphereFields { centre: [2.0, 2.0, 3.0], radius: 0.0, surface: 1 }];
    let points = [SQUARE[0], SQUARE[1], SQUARE[2], SQUARE[3], [2.0, 2.0, 3.0]];
    let fields = model(&spheres, &[], &points, &[[0, 1, 4]], &[2]);
    let shape = unsafe { a3d_rust_dynamic_model_shape(&mut engine, &fields) };

    assert!(near(volume(&engine, shape), 16.0));
}

#[test]
fn a_model_with_nothing_solid_gives_no_shape() {
    let mut engine = engine();
    let spheres = [SphereFields { centre: [0.0; 3], radius: 0.0, surface: 1 }];
    let empty = model(&spheres, &[], &[], &[], &[]);
    let line = model(&[], &[], &SQUARE[..2], &[], &[]);

    assert_eq!(unsafe { a3d_rust_static_model_shape(&mut engine, &empty) }, ShapeRef::NONE);
    assert_eq!(unsafe { a3d_rust_dynamic_model_shape(&mut engine, &line) }, ShapeRef::NONE);
}

#[test]
fn triangles_naming_corners_a_model_lacks_are_left_out() {
    let mut engine = engine();
    let fields = model(&[], &[], &SQUARE, &[[0, 1, 2], [0, 2, 9]], &[5, 6]);
    let shape = unsafe { a3d_rust_static_model_shape(&mut engine, &fields) };

    assert_ne!(shape, ShapeRef::NONE);
}

#[test]
fn a_forgotten_shape_is_gone_and_forgetting_it_again_does_nothing() {
    let mut engine = engine();
    let shape = a3d_rust_sphere_shape(&mut engine, 1.0, &[0.0; 3], 0);

    a3d_rust_forget_shape(&mut engine, shape);
    a3d_rust_forget_shape(&mut engine, shape);

    assert_eq!(volume(&engine, shape), 0.0);
    assert_eq!(reach(&engine, ShapeRef::NONE), 0.0);
}

#[test]
fn shapes_made_and_forgotten_over_and_over_keep_few_numbers() {
    let mut engine = engine();
    let mut last = ShapeRef::NONE;

    for _ in 0..1000 {
        last = a3d_rust_sphere_shape(&mut engine, 1.0, &[0.0; 3], 0);
        a3d_rust_forget_shape(&mut engine, last);
    }

    assert_eq!(last, a3d_rust_sphere_shape(&mut engine, 1.0, &[0.0; 3], 0));
}
