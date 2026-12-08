use super::bodies::BodyRef;
use super::shapes::ShapeRef;
use super::step::SideRecord;
use super::{pose, vector, Engine};
use crate::filter::Context;
use crate::queries::{Hit, Reach};
use crate::world::Side;

/// What a query may meet: the kinds of its collide bits, a world and an
/// interior (negative for every one), and up to two bodies it passes.
#[repr(C)]
pub struct ReachFields {
    pub flags: u8,
    pub world: i32,
    pub interior: i32,
    pub ignore: [BodyRef; 2],
}

impl ReachFields {
    fn reach(&self) -> Reach {
        let ignore = self.ignore.map(|body| (body != BodyRef::NONE).then(|| body.id()));

        Reach { flags: self.flags, context: Context::of(self.world, self.interior), ignore }
    }
}

/// Where a query met something: its side, the point, the normal facing the
/// query, the surface there, the share of the way and whether a triangle was
/// met from behind.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HitRecord {
    pub side: SideRecord,
    pub point: [f32; 3],
    pub normal: [f32; 3],
    pub surface: u8,
    pub fraction: f32,
    pub back: bool,
}

impl HitRecord {
    fn of(hit: Hit) -> HitRecord {
        HitRecord {
            side: SideRecord::of(&Side { tag: hit.tag, id: hit.id }),
            point: hit.point.to_array(),
            normal: hit.normal.to_array(),
            surface: hit.surface,
            fraction: hit.fraction,
            back: hit.back,
        }
    }
}

/// Copies as many records as there is room for and gives how many it copied.
///
/// # Safety
/// `output` has room for `size` records, or `size` is zero.
unsafe fn fill<T: Copy>(records: &[T], output: *mut T, size: u32) -> u32 {
    let count = records.len().min(size as usize);

    if count > 0 {
        unsafe { std::ptr::copy_nonoverlapping(records.as_ptr(), output, count) };
    }

    count as u32
}

/// The first thing between two points. False when nothing is there.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_cast_ray(engine: &Engine, from: &[f32; 3], to: &[f32; 3], reach: &ReachFields, output: &mut HitRecord) -> bool {
    let found = engine.core.cast_ray(vector(from), vector(to), &reach.reach());

    found.map(|hit| *output = HitRecord::of(hit)).is_some()
}

/// Everything between two points, nearest first, as much as `hits` has room
/// for; gives how many it wrote.
///
/// # Safety
/// `hits` has room for `size` records, or `size` is zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_cast_ray_all(engine: &Engine, from: &[f32; 3], to: &[f32; 3], reach: &ReachFields, hits: *mut HitRecord, size: u32) -> u32 {
    let found: Vec<HitRecord> = engine.core.cast_ray_all(vector(from), vector(to), &reach.reach(), size as usize).into_iter().map(HitRecord::of).collect();

    unsafe { fill(&found, hits, size) }
}

/// The first thing a sphere meets moving between two points. False when it
/// meets nothing.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_sweep_sphere(engine: &Engine, radius: f32, from: &[f32; 3], to: &[f32; 3], reach: &ReachFields, output: &mut HitRecord) -> bool {
    let found = engine.core.sweep_sphere(radius, vector(from), vector(to), &reach.reach());

    found.map(|hit| *output = HitRecord::of(hit)).is_some()
}

/// Each body and map piece a shape placed at a pose overlaps, once, as many
/// as `found` has room for; gives how many there are in all, so a `size` of
/// zero tells whether the shape touches anything.
///
/// # Safety
/// `found` has room for `size` records, or `size` is zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_overlap_shape(engine: &Engine, shape: ShapeRef, position: &[f32; 3], rotation: &[f32; 4], reach: &ReachFields, found: *mut SideRecord, size: u32) -> u32 {
    let Some(forms) = engine.shapes.get(shape) else { return 0 };
    let sides: Vec<SideRecord> = engine.core.overlap(forms, pose(position, rotation), &reach.reach()).iter().map(SideRecord::of).collect();

    unsafe { fill(&sides, found, size) };
    sides.len() as u32
}

/// Whether a point lies inside a sphere or box of the map, never a mesh.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_in_solid_map(engine: &Engine, point: &[f32; 3], reach: &ReachFields) -> bool {
    engine.core.in_solid_map(vector(point), &reach.reach())
}
