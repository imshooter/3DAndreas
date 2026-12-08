use super::shapes::ShapeRef;
use super::{pose, slice, Engine};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};

/// Places a model of the map as a placement's piece, in place of any piece
/// it had. False when the shape is gone.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_add_piece(engine: &mut Engine, placement: u32, shape: ShapeRef, position: &[f32; 3], rotation: &[f32; 4], interior: i32) -> bool {
    let Some(forms) = engine.shapes.get(shape) else { return false };
    let tag = Tag { kind: Kind::Map, index: placement, collides: COLLIDE_ALL, context: Context::of(-1, interior) };

    engine.core.add_piece(tag, pose(position, rotation), forms);
    true
}

/// Takes a placement's piece out of every world or puts it back.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_piece_enabled(engine: &mut Engine, placement: u32, enabled: bool) {
    engine.core.set_piece_enabled(placement, enabled);
}

/// The worlds a placement's piece is gone from, none to show it everywhere.
///
/// # Safety
/// `worlds` holds `count` values, or `count` is zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_hide_piece(engine: &mut Engine, placement: u32, worlds: *const i32, count: u32) {
    engine.core.hide_piece(placement, unsafe { slice(worlds, count) }.to_vec());
}

/// Wakes every body touching or resting on a placement's piece.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_wake_around_piece(engine: &mut Engine, placement: u32) {
    engine.core.wake_around_piece(placement);
}
