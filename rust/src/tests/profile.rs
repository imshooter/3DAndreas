use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};
use crate::math::{Pose, Rotation, Vector};
use crate::shapes::{self, ModelParts};
use crate::tests::{cuboid, dynamic, fixed};
use crate::world::{BodyId, BodySpec, Core, Layer, Settings};
use rapier3d::prelude::{QueryFilter, Ray};
use std::collections::HashMap;

struct Reader {
    bytes: Vec<u8>,
    at: usize,
}

impl Reader {
    fn u32(&mut self) -> u32 {
        let word: [u8; 4] = self.bytes[self.at..self.at + 4].try_into().unwrap();

        self.at += 4;
        u32::from_le_bytes(word)
    }

    fn f32(&mut self) -> f32 {
        f32::from_bits(self.u32())
    }

    fn vector(&mut self) -> Vector {
        Vector::new(self.f32(), self.f32(), self.f32())
    }
}

fn model(reader: &mut Reader) -> ModelParts {
    let mut parts = ModelParts::default();

    for _ in 0..reader.u32() {
        let centre = reader.vector();

        parts.spheres.push((centre, reader.f32(), 0));
    }

    for _ in 0..reader.u32() {
        let centre = reader.vector();
        let half = reader.vector();

        parts.boxes.push((centre - half, centre + half, 0));
    }

    parts.vertices = (0..reader.u32()).map(|_| reader.vector()).collect();
    parts.triangles = (0..reader.u32()).map(|_| [reader.u32(), reader.u32(), reader.u32()]).collect();
    parts.triangle_surfaces = vec![0; parts.triangles.len()];
    parts
}

fn load(core: &mut Core, path: &str) {
    let mut reader = Reader { bytes: std::fs::read(path).unwrap(), at: 8 };
    let models: HashMap<u32, Vec<crate::shapes::Built>> = (0..reader.u32()).map(|_| (reader.u32(), shapes::static_model(&model(&mut reader)))).collect();

    for placement in 0..reader.u32() {
        let id = reader.u32();
        let at = reader.vector();
        let rotation = Rotation::from_xyzw(reader.f32(), reader.f32(), reader.f32(), reader.f32());
        let Some(forms) = models.get(&id) else { continue };
        let tag = Tag { kind: Kind::Map, index: placement, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

        core.add_piece(tag, Pose::from_parts(at, rotation), forms);
    }
}

/// The stress test's random numbers, the same each run.
struct Random(u32);

impl Random {
    fn below(&mut self, range: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0 % range
    }

    fn spread(&mut self, half: u32) -> f32 {
        self.below(half * 2) as f32 - half as f32
    }
}

/// The time of each stage of Rapier's steps after the first, which inserts
/// the whole map, and the bodies awake through them.
#[derive(Default)]
struct Timings {
    steps: f64,
    broad: f64,
    narrow: f64,
    solver: f64,
    ccd: f64,
    islands: f64,
    other: f64,
    whole: f64,
    awake: f64,
}

impl Timings {
    fn add(&mut self, core: &Core) {
        let counters = &core.physics.physics_pipeline.counters;

        self.steps += 1.0;
        self.broad += counters.cd.broad_phase_time.time_ms() * 1000.0;
        self.narrow += counters.cd.narrow_phase_time.time_ms() * 1000.0;
        self.solver += counters.solver_time_ms() * 1000.0;
        self.ccd += counters.stages.ccd_time.time_ms() * 1000.0;
        self.islands += (counters.stages.island_construction_time.time_ms() + counters.stages.island_constraints_collection_time.time_ms()) * 1000.0;
        self.other += (counters.stages.update_time.time_ms() + counters.stages.user_changes.time_ms()) * 1000.0;
        self.whole += counters.step_time_ms() * 1000.0;
        self.awake += core.awake_bodies().len() as f64;
    }

    fn print(&self, scenario: &str) {
        let steps = self.steps;

        println!("core {scenario}, us a step: step {:.1}, broad {:.1}, narrow {:.1}, solver {:.1}, ccd {:.1}, islands {:.1}, updates and user changes {:.1}, {:.1} awake on average", self.whole / steps, self.broad / steps, self.narrow / steps, self.solver / steps, self.ccd / steps, self.islands / steps, self.other / steps, self.awake / steps);
    }
}

fn mapped_core() -> Core {
    let mut core = Core::new(Settings::default());

    core.physics.physics_pipeline.counters.enable();
    load(&mut core, &std::env::var("A3D_MAP").unwrap());
    core.step(STEP);
    core
}

const STEP: f32 = 1.0 / 60.0;
const BENCH: Vector = Vector::new(1700.0, -2500.0, 12.55);

fn object(index: u32) -> Tag {
    Tag { kind: Kind::Object, index, collides: COLLIDE_ALL, context: Context::of(0, 0) }
}

/// The stress test's bots as the component keeps them: upright capsules that
/// never sleep, sent each step toward where the player is, here a point of the
/// arena they walk to and then another; `A3D_BOTS` of them, 50 by default.
struct Walkers {
    bots: Vec<(BodyId, Vector)>,
}

impl Walkers {
    fn new(core: &mut Core, random: &mut Random) -> Walkers {
        let count = std::env::var("A3D_BOTS").map_or(50, |count| count.parse().unwrap());
        let place = |random: &mut Random| BENCH + Vector::new(random.spread(28), random.spread(28), 1.0);
        let bots = (0..count).map(|index| {
            let tag = Tag { kind: Kind::Player, index, collides: COLLIDE_ALL, context: Context::of(0, 0) };
            let spec = BodySpec { layer: Layer::Player, mass: 80.0, friction: 0.2, restitution: 1.0, gravity_scale: 0.0, angular_damping: 0.05, ccd: false, can_sleep: false, rotates: false, ..dynamic(tag, Pose::from_translation(place(random)), vec![shapes::upright_capsule(0.55, 0.35, 0)]) };

            (core.add_body(spec), place(random))
        }).collect();

        Walkers { bots }
    }

    fn walk(&mut self, core: &mut Core, random: &mut Random) {
        for (body, target) in &mut self.bots {
            let offset = *target - core.pose(*body).unwrap().translation;

            if offset.length() < 0.5 {
                *target = BENCH + Vector::new(random.spread(28), random.spread(28), 1.0);
            }

            core.set_linear_velocity(*body, offset.normalize_or_zero() * 1.4, true);
        }
    }
}

/// Times the scenarios of `tests/stress.pwn` on the core alone, from a map
/// exported by `dev/experiments/a3d-rapier`: `A3D_MAP=<map.bin> cargo test
/// --release --features timing profile -- --ignored --nocapture`.
#[test]
#[ignore]
fn throws_profile() {
    let mut core = mapped_core();
    let mut random = Random(0x2545_F491);
    let mut timings = Timings::default();
    let mut walkers = Walkers::new(&mut core, &mut random);

    for step in 0..3600 {
        walkers.walk(&mut core, &mut random);

        if step % 600 == 0 {
            for index in 0..100 {
                let angle = (random.below(360) as f32).to_radians();
                let speed = 3.0 + random.below(50) as f32 / 10.0;
                let at = BENCH + Vector::new(random.spread(20), random.spread(20), 1.0);
                let body = core.add_body(BodySpec { restitution: 0.3, ..dynamic(object(index), Pose::from_parts(at, Rotation::from_rotation_z(angle)), vec![cuboid(Vector::new(0.15, 0.1, 0.1), 0)]) });

                core.set_linear_velocity(body, Vector::new(speed * angle.cos(), speed * angle.sin(), 2.0 + random.below(30) as f32 / 10.0), true);
            }
        }

        core.step(STEP);
        timings.add(&core);

        for stop in core.events().stops.clone() {
            core.remove_body(stop.id.unwrap());
        }
    }

    timings.print("throws");
}

#[test]
#[ignore]
fn crowd_profile() {
    let mut core = mapped_core();
    let mut random = Random(0x2545_F491);
    let mut timings = Timings::default();
    let wall = |core: &mut Core, at: Vector, half: Vector| core.add_body(fixed(Tag { kind: Kind::Static, ..object(0) }, Pose::from_translation(BENCH + at), vec![cuboid(half, 0)]));

    wall(&mut core, Vector::new(0.0, -30.0, 2.0), Vector::new(30.0, 0.5, 2.0));
    wall(&mut core, Vector::new(0.0, 30.0, 2.0), Vector::new(30.0, 0.5, 2.0));
    wall(&mut core, Vector::new(-30.0, 0.0, 2.0), Vector::new(0.5, 30.0, 2.0));
    wall(&mut core, Vector::new(30.0, 0.0, 2.0), Vector::new(0.5, 30.0, 2.0));

    let boxes: Vec<BodyId> = (0..500).map(|index| {
        let at = BENCH + Vector::new(random.spread(28), random.spread(28), 0.4);
        let turn = Rotation::from_rotation_z((random.below(360) as f32).to_radians());

        core.add_body(BodySpec { mass: 2.0, restitution: 0.3, ..dynamic(object(index), Pose::from_parts(at, turn), vec![cuboid(Vector::splat(0.4), 0)]) })
    }).collect();

    let mut walkers = Walkers::new(&mut core, &mut random);

    for step in 0..3600 {
        walkers.walk(&mut core, &mut random);

        if step % 120 == 0 {
            for _ in 0..50 {
                let angle = (random.below(360) as f32).to_radians();
                let speed = 2.0 + random.below(40) as f32 / 10.0;
                let body = boxes[random.below(500) as usize];

                core.set_linear_velocity(body, Vector::new(speed * angle.cos(), speed * angle.sin(), random.below(40) as f32 / 10.0), true);
            }
        }

        core.step(STEP);
        timings.add(&core);
    }

    timings.print("crowd");
}

/// Times the shots of the server's ray bench: 100 m from 1.5 m above the
/// ground in many directions, through the core's `cast_ray` and through
/// Rapier's bare pipeline.
#[test]
#[ignore]
fn rays_profile() {
    let core = mapped_core();
    let mut random = Random(0x2545_F491);
    let reach = crate::tests::everywhere();
    let down = Vector::new(0.0, 0.0, -550.0);
    let mut origins = Vec::new();

    while origins.len() < 2000 {
        let top = Vector::new(random.spread(2900), random.spread(2900), 500.0);

        if let Some(hit) = core.cast_ray(top, top + down, &reach).filter(|hit| hit.point.z > 0.5) {
            origins.push(hit.point + Vector::Z * 1.5);
        }
    }

    let shots: Vec<(Vector, Vector)> = (0..100_000).map(|i| {
        let from = origins[i % origins.len()];
        let angle = (((i * 37) % 360) as f32).to_radians();

        (from, from + Vector::new(100.0 * angle.cos(), 100.0 * angle.sin(), (i % 7) as f32 - 3.0))
    }).collect();

    let start = std::time::Instant::now();
    let hits = shots.iter().filter(|(from, to)| core.cast_ray(*from, *to, &reach).is_some()).count();
    let ours = start.elapsed().as_secs_f64() * 1e6 / shots.len() as f64;

    let start = std::time::Instant::now();
    let pipeline = core.physics.query_pipeline_with_filter(QueryFilter::default());
    let bare = shots.iter().filter(|(from, to)| pipeline.cast_ray_and_get_normal(&Ray::new(*from, (*to - *from).normalize()), (*to - *from).length(), true).is_some()).count();
    let rapier = start.elapsed().as_secs_f64() * 1e6 / shots.len() as f64;

    println!("core rays: cast_ray {ours:.2} us ({hits} hits), bare pipeline {rapier:.2} us ({bare} hits)");
}
