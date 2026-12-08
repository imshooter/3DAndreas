use crate::tests::{everywhere};
mod bodies;
mod layout;
mod map;
mod queries;
mod step;
mod shapes;

use crate::abi::map::*;
use crate::abi::shapes::*;
use crate::abi::*;
use crate::filter::Context;
use crate::math::Vector;
use crate::queries::Reach;
use crate::filter::Kind;

pub(super) fn engine() -> Box<Engine> {
    started(false)
}

pub(super) fn started(colandreas: bool) -> Box<Engine> {
    unsafe { Box::from_raw(a3d_rust_start(&SettingsFields { gravity: 9.81, contact_distance: 0.02, colandreas })) }
}

pub(super) fn near(value: f32, expected: f32) -> bool {
    (value - expected).abs() < 1e-3
}

/// What a ray straight down through (0.5, 0.5) meets first, in a world and an interior.
pub(super) fn down(engine: &Engine, world: i32, interior: i32) -> Option<(Kind, u32, f32)> {
    let reach = Reach { context: Context::of(world, interior), ..everywhere() };

    engine.core.cast_ray(Vector::new(0.5, 0.5, 10.0), Vector::new(0.5, 0.5, -10.0), &reach).map(|hit| (hit.tag.kind, hit.tag.index, hit.point.z))
}

/// A 4 by 4 floor whose top is at height 0.
pub(super) fn floor(engine: &mut Engine, placement: u32, interior: i32) -> bool {
    let shape = a3d_rust_box_shape(engine, &[4.0, 4.0, 2.0], &[0.0; 3], 4);

    a3d_rust_add_piece(engine, placement, shape, &[0.0, 0.0, -1.0], &[0.0, 0.0, 0.0, 1.0], interior)
}
