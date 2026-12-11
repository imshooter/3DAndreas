use crate::discs::{self, Disc, Kind, Pocket, Rules, Step, Table, Wall};
use crate::trial;

const RULES: Rules = Rules { rolling: 0.05, damping: 0.3, stop: 0.01, tick: 0.1 };
const RADIUS: f32 = 0.04;
const EMPTY: Step = Step { disc: -1, kind: Kind::Move, time: 0, x: 0.0, y: 0.0, next: -1, other: -1, speed: 0.0 };

fn disc(x: f32, y: f32) -> Disc {
    Disc { x, y, radius: RADIUS, bounce: 0.95, live: true }
}

fn strike(walls: &[Wall], pockets: &[Pocket], discs: &mut [Disc], speed_x: f32, speed_y: f32, most: usize) -> (Vec<Step>, discs::Ending) {
    let mut steps = vec![EMPTY; most + discs.len()];
    let mut table = Table { rules: RULES, walls, pockets, discs };
    let ending = discs::run(&mut table, 0, speed_x, speed_y, 20.0, most, &mut steps);
    steps.truncate(ending.steps);
    (steps, ending)
}

#[test]
fn a_struck_disc_knocks_the_other_ahead() {
    let mut discs = [disc(0.0, 0.0), disc(0.5, 0.0)];
    let (steps, _) = strike(&[], &[], &mut discs, 2.0, 0.0, 512);
    let knock = steps.iter().position(|s| s.kind == Kind::Knock).expect("a knock");

    assert_eq!(steps[knock].disc, 0);
    assert_eq!(steps[knock].other, 1);
    assert_eq!(steps[knock + 1].disc, 1);
    assert!(discs[1].x > 0.5 + 0.1, "the other disc rolls on");
    assert!(discs[0].x < discs[1].x - 2.0 * RADIUS + 1e-4, "they never overlap");
}

#[test]
fn a_wall_sends_a_disc_back() {
    let walls = [Wall { from_x: 0.3, from_y: -1.0, to_x: 0.3, to_y: 1.0, bounce: 0.8, keep: 0.95 }];
    let mut discs = [disc(0.0, 0.0)];
    let (steps, _) = strike(&walls, &[], &mut discs, 1.5, 0.0, 512);
    let wall = steps.iter().find(|s| s.kind == Kind::Wall).expect("a wall");

    assert!((wall.x - (0.3 - RADIUS)).abs() < 1e-4, "it touches the wall with its edge");
    assert!(discs[0].x < wall.x, "it comes back");
}

#[test]
fn the_end_of_a_wall_bounces_like_a_point() {
    let walls = [Wall { from_x: 0.3, from_y: 0.0, to_x: 0.3, to_y: 1.0, bounce: 0.8, keep: 0.95 }];
    let mut discs = [disc(0.0, -0.01)];
    let (steps, _) = strike(&walls, &[], &mut discs, 1.5, 0.0, 512);
    let wall = steps.iter().find(|s| s.kind == Kind::Wall).expect("the end of the wall");

    assert!(((wall.x - 0.3).powi(2) + wall.y.powi(2)).sqrt() - RADIUS < 1e-4);
    assert!(discs[0].y < -0.01, "it glances off downwards");
}

#[test]
fn a_disc_falls_in_a_pocket() {
    let pockets = [Pocket { x: 0.6, y: 0.0, radius: 0.05 }];
    let mut discs = [disc(0.0, 0.0)];
    let (steps, _) = strike(&[], &pockets, &mut discs, 2.0, 0.0, 512);

    assert_eq!(steps.last().unwrap().kind, Kind::Pocket);
    assert_eq!(steps.last().unwrap().other, 0);
    assert!(!discs[0].live);
}

#[test]
fn a_lone_disc_slows_to_a_stop() {
    let mut discs = [disc(0.0, 0.0)];
    let (steps, ending) = strike(&[], &[], &mut discs, 1.0, 0.0, 4096);
    let speed_left = 1.0f32 - (RULES.rolling + RULES.damping) * RULES.tick;

    assert!(steps.iter().all(|s| s.kind == Kind::Move));
    assert!(steps[1].x > 0.0 && (steps[1].x - 0.1).abs() < 1e-5, "it rolls a tick at full speed");
    assert!(speed_left < 1.0);
    assert!(ending.time < 20.0, "it stops before the limit");
    assert_eq!(steps.iter().filter(|s| s.next == -1).count(), 1, "one disc, one last step");
}

#[test]
fn a_run_stops_writing_at_its_steps() {
    let mut discs = [disc(0.0, 0.0), disc(0.3, 0.0), disc(0.6, 0.0)];
    let (steps, _) = strike(&[], &[], &mut discs, 3.0, 0.0, 12);

    assert!(steps.len() <= 12 + 3);
}

#[test]
fn a_trial_tells_the_first_touch_the_fall_and_the_clearance() {
    let walls = [Wall { from_x: 1.0, from_y: -1.0, to_x: 1.0, to_y: 1.0, bounce: 0.8, keep: 0.95 }];
    let pockets = [Pocket { x: 1.2, y: 0.0, radius: 0.05 }, Pocket { x: 0.95, y: 0.0, radius: 0.05 }];
    let start = [disc(0.0, 0.0), disc(0.5, 0.0), disc(0.25, 0.2)];
    let mut discs = start;
    let (steps, ending) = strike(&walls, &pockets, &mut discs, 2.5, 0.0, 1024);
    let mut fallen = [0; 3];
    let mut clearance = [0.0; 3];
    let read = trial::read(&steps, &start, &pockets, 0, ending.time, &mut fallen, &mut clearance);

    assert_eq!(read.first_touch, 1);
    assert_eq!(read.first_fallen, 1);
    assert_eq!(fallen, [-1, 1, -1]);
    assert_eq!(clearance[0], -1.0);
    assert!((clearance[2] - (0.2 - 2.0 * RADIUS)).abs() < 1e-4, "the third disc stood 0.2 beside the path");
    assert!(read.nearest_pocket > 0.0);
}
