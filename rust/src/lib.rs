//! The C boundary of the Rust core of 3DAndreas. Called from the main thread only.

pub mod discs;
pub mod trial;

#[cfg(test)]
mod tests;

use std::cell::RefCell;
use std::slice;

pub use discs::{Disc, Ending, Kind, Pocket, Rules, Step, Table, Wall};
pub use trial::Trial;

const EMPTY_STEP: Step = Step { disc: -1, kind: Kind::Move, time: 0, x: 0.0, y: 0.0, next: -1, other: -1, speed: 0.0 };

thread_local! {
    static TRIAL_STEPS: RefCell<Vec<Step>> = const { RefCell::new(Vec::new()) };
}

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

/// Strikes `cue` on a copy of a table and reads what happened: `discs` holds where the discs start
/// and gets where they end, `fallen` the pocket of each disc that fell, and `clearance` the closest
/// gap between the struck disc and each other one before its first touch. See `trial::read`.
///
/// # Safety
///
/// Every pointer holds as many elements as its count, `fallen` and `clearance` as many as `discs`.
#[no_mangle]
pub unsafe extern "C" fn a3d_try_discs(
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
    fallen: *mut i32,
    clearance: *mut f32,
    trial: *mut Trial,
) {
    let start = view(discs, disc_count).to_vec();
    let mut table = Table { rules, walls: view(walls, wall_count), pockets: view(pockets, pocket_count), discs: view_mut(discs, disc_count) };

    TRIAL_STEPS.with(|cell| {
        let mut steps = cell.borrow_mut();
        let capacity = most + disc_count;
        if steps.len() < capacity {
            steps.resize(capacity, EMPTY_STEP);
        }
        let ending = discs::run(&mut table, cue, speed_x, speed_y, limit, most, &mut steps[..capacity]);
        *trial = trial::read(&steps[..ending.steps], &start, table.pockets, cue, ending.time, view_mut(fallen, disc_count), view_mut(clearance, disc_count));
    });
}
