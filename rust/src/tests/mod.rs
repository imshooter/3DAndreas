mod abi;
#[cfg(feature = "timing")]
mod profile;
mod bodies;
mod filter;
mod queries;
mod shapes;
mod sleep;
mod water;
mod world;

use crate::filter::{Context, Tag, COLLIDE_ALL};
use crate::math::{Pose, Vector};
use crate::queries::Reach;
use crate::shapes::Built;
use crate::world::{BodySpec, Layer, Motion};

pub(crate) fn everywhere() -> Reach {
    Reach { flags: COLLIDE_ALL, context: Context::of(-1, -1), ignore: [None, None] }
}

pub(crate) fn sphere(radius: f32, surface: u8) -> Built {
    crate::shapes::described_sphere(radius, Vector::ZERO, surface)
}

pub(crate) fn cuboid(half: Vector, surface: u8) -> Built {
    crate::shapes::described_box(half * 2.0, Vector::ZERO, surface)
}

pub(crate) fn dynamic(tag: Tag, pose: Pose, forms: Vec<Built>) -> BodySpec {
    BodySpec {
        tag,
        motion: Motion::Dynamic,
        layer: Layer::Moving,
        sensor: false,
        pose,
        forms,
        mass: 0.0,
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

pub(crate) fn fixed(tag: Tag, pose: Pose, forms: Vec<Built>) -> BodySpec {
    BodySpec { motion: Motion::Static, layer: Layer::Static, restitution: 1.0, ccd: false, ..dynamic(tag, pose, forms) }
}

pub(crate) fn kinematic(tag: Tag, pose: Pose, forms: Vec<Built>) -> BodySpec {
    BodySpec { motion: Motion::Kinematic, ..fixed(tag, pose, forms) }
}

pub(crate) fn sensor(tag: Tag, pose: Pose, forms: Vec<Built>) -> BodySpec {
    BodySpec { sensor: true, can_sleep: false, ..kinematic(tag, pose, forms) }
}
