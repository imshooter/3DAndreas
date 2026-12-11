//! What a strike did, read from the steps of its run: the disc the struck one touched first, which
//! discs fell and where, the walls touched after that first touch, and how close the struck disc
//! came to the pockets and to the other discs before it touched one.

use crate::discs::{Disc, Kind, Pocket, Step};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Trial {
    /// The disc the struck one touched first, or `-1`.
    pub first_touch: i32,
    /// The first disc other than the struck one to fall, or `-1`.
    pub first_fallen: i32,
    /// Walls touched by any disc after the first touch.
    pub walls_after_touch: i32,
    /// Whether a disc other than the struck one touched a wall after the first touch.
    pub other_touched_wall: bool,
    /// Seconds until every disc stopped or the run ended.
    pub time: f32,
    /// How close the edge of the struck disc came to the edge of a pocket.
    pub nearest_pocket: f32,
}

/// The distance from a point to a segment.
fn segment_distance(px: f32, py: f32, ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    let (dx, dy) = (bx - ax, by - ay);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 { (((px - ax) * dx + (py - ay) * dy) / length2).clamp(0.0, 1.0) } else { 0.0 };
    let (cx, cy) = (ax + dx * t - px, ay + dy * t - py);
    (cx * cx + cy * cy).sqrt()
}

/// The path of a disc as the points of its steps, in order.
fn path(steps: &[Step], disc: usize) -> Vec<(f32, f32, usize)> {
    steps.iter().enumerate().filter(|(_, s)| s.disc as usize == disc).map(|(index, s)| (s.x, s.y, index)).collect()
}

/// Reads a run of `struck` that started from `start`. `fallen` gets the pocket of each disc that
/// fell, `-1` for the others, and `clearance` the closest gap between the struck disc and each other
/// disc before the first touch, `-1` for the struck one and the discs off the table.
pub fn read(steps: &[Step], start: &[Disc], pockets: &[Pocket], struck: usize, time: f32, fallen: &mut [i32], clearance: &mut [f32]) -> Trial {
    let mut trial = Trial { first_touch: -1, first_fallen: -1, walls_after_touch: 0, other_touched_wall: false, time, nearest_pocket: 1e9 };
    let mut touch_step = usize::MAX;

    fallen.iter_mut().for_each(|f| *f = -1);

    for (index, step) in steps.iter().enumerate() {
        let disc = step.disc as usize;
        match step.kind {
            Kind::Knock if disc == struck && trial.first_touch < 0 => {
                trial.first_touch = step.other;
                touch_step = index;
            }
            Kind::Wall if index > touch_step => {
                trial.walls_after_touch += 1;
                trial.other_touched_wall |= disc != struck;
            }
            Kind::Pocket => {
                fallen[disc] = step.other;
                if disc != struck && trial.first_fallen < 0 {
                    trial.first_fallen = step.disc;
                }
            }
            _ => {}
        }
    }

    let route = path(steps, struck);
    let radius = start[struck].radius;

    for pocket in pockets {
        let reach = pocket.radius + radius;
        for pair in route.windows(2) {
            let gap = segment_distance(pocket.x, pocket.y, pair[0].0, pair[0].1, pair[1].0, pair[1].1) - reach;
            trial.nearest_pocket = trial.nearest_pocket.min(gap);
        }
    }

    for (i, (disc, gap)) in start.iter().zip(clearance.iter_mut()).enumerate() {
        *gap = -1.0;
        if i == struck || !disc.live {
            continue;
        }
        let mut nearest = 1e9f32;
        for pair in route.windows(2).filter(|pair| pair[0].2 < touch_step) {
            nearest = nearest.min(segment_distance(disc.x, disc.y, pair[0].0, pair[0].1, pair[1].0, pair[1].1) - radius - disc.radius);
        }
        *gap = nearest;
    }

    trial
}
