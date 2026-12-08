//! The C boundary: every call the component makes, the records it passes and
//! the numbers that stand for bodies and shapes on its side.

pub mod bodies;
pub mod map;
pub mod queries;
pub mod shapes;
pub mod step;

use crate::math::{Pose, Rotation, Vector};
use crate::shapes::Axis;
use crate::world::{Core, Layer, Motion, Settings};
use shapes::Shapes;
use step::Records;

pub struct Engine {
    pub(crate) core: Core,
    shapes: Shapes,
    records: Records,
}

#[repr(C)]
pub struct SettingsFields {
    pub gravity: f32,
    pub contact_distance: f32,
    pub colandreas: bool,
}

/// A new world, the component's until it hands it to `a3d_rust_stop`.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_start(settings: &SettingsFields) -> *mut Engine {
    let core = Core::new(Settings { gravity: settings.gravity, contact_distance: settings.contact_distance, colandreas: settings.colandreas });

    Box::into_raw(Box::new(Engine { core, shapes: Shapes::default(), records: Records::default() }))
}

/// # Safety
/// `engine` comes from `a3d_rust_start` and is used no more, or is null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_stop(engine: *mut Engine) {
    if !engine.is_null() {
        drop(unsafe { Box::from_raw(engine) });
    }
}

/// What the component names by a small number, counted from 0 in the order of
/// `ALL`.
trait Numbered: Copy + 'static {
    const ALL: &'static [Self];

    fn numbered(value: u8) -> Option<Self> {
        Self::ALL.get(value as usize).copied()
    }
}

impl Numbered for Motion {
    const ALL: &'static [Motion] = &[Motion::Static, Motion::Kinematic, Motion::Dynamic];
}

impl Numbered for Layer {
    const ALL: &'static [Layer] = &[Layer::Static, Layer::Moving, Layer::Player];
}

impl Numbered for Axis {
    const ALL: &'static [Axis] = &[Axis::X, Axis::Y, Axis::Z];
}

fn vector(value: &[f32; 3]) -> Vector {
    Vector::from_array(*value)
}

/// A turn from a quaternion as x, y, z, w; one of no length is no turn.
fn turn(rotation: &[f32; 4]) -> Rotation {
    let quaternion = Rotation::from_array(*rotation);

    if quaternion.length_squared() > 1e-12 { quaternion.normalize() } else { Rotation::IDENTITY }
}

fn pose(position: &[f32; 3], rotation: &[f32; 4]) -> Pose {
    Pose::from_parts(vector(position), turn(rotation))
}

/// # Safety
/// `data` points at `count` values, or `count` is zero.
pub(crate) unsafe fn slice<'a, T>(data: *const T, count: u32) -> &'a [T] {
    if data.is_null() || count == 0 { &[] } else { unsafe { std::slice::from_raw_parts(data, count as usize) } }
}
