//! The C boundary of the Rust core of 3DAndreas. Called from the main thread only.

pub mod discs;

#[cfg(test)]
mod tests;

use std::slice;

pub use discs::{Disc, Ending, Kind, Pocket, Rules, Step, Table, Wall};

unsafe fn view<'a, T>(data: *const T, count: usize) -> &'a [T] {
    if count == 0 { &[] } else { slice::from_raw_parts(data, count) }
}

unsafe fn view_mut<'a, T>(data: *mut T, count: usize) -> &'a mut [T] {
    if count == 0 { &mut [] } else { slice::from_raw_parts_mut(data, count) }
}

/// Runs a disc table from where its discs stand and moves them: see `discs::run`. `steps` has room
/// for `capacity` steps, at least `most` plus the discs. Returns the steps written.
///
/// # Safety
///
/// Every pointer holds as many elements as its count.
#[no_mangle]
pub unsafe extern "C" fn a3d_run_discs(
    rules: Rules,
    walls: *const Wall,
    wall_count: usize,
    pockets: *const Pocket,
    pocket_count: usize,
    discs: *mut Disc,
    disc_count: usize,
    cue: usize,
    speed_x: f32,
    speed_y: f32,
    limit: f32,
    most: usize,
    steps: *mut Step,
    capacity: usize,
) -> usize {
    let mut table = Table { rules, walls: view(walls, wall_count), pockets: view(pockets, pocket_count), discs: view_mut(discs, disc_count) };
    let most = most.min(capacity.saturating_sub(disc_count));
    discs::run(&mut table, cue, speed_x, speed_y, limit, most, view_mut(steps, capacity)).steps
}
