use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::shape::TriMeshFlags;
use rapier3d::prelude::*;
use std::f32::consts::FRAC_PI_2;
use std::sync::Arc;

pub const MINIMUM_HALF_EXTENT: f32 = 0.005;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    /// Parry stands a cylinder on Y.
    fn rotation(self) -> Rotation {
        match self {
            Axis::X => Rotation::from_rotation_z(FRAC_PI_2),
            Axis::Y => Rotation::IDENTITY,
            Axis::Z => Rotation::from_rotation_x(FRAC_PI_2),
        }
    }
}

/// The game surface of a shape, one for all of it or one for each part or
/// triangle, found by the subshape a query reports.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Surfaces {
    One(u8),
    Each(Arc<[u8]>),
}

impl Surfaces {
    pub fn of(&self, subshape: u32) -> u8 {
        match self {
            Surfaces::One(surface) => *surface,
            Surfaces::Each(all) => all.get(subshape as usize).or(all.first()).copied().unwrap_or(0),
        }
    }
}

/// A shape placed in its body.
#[derive(Clone)]
pub struct Built {
    pub shape: SharedShape,
    pub local: Pose,
    pub surfaces: Surfaces,
}

/// The collision of a model as the database holds it: spheres as centre,
/// radius and surface, boxes as their corners and surface, and triangles.
#[derive(Default)]
pub struct ModelParts {
    pub spheres: Vec<(Vector, f32, u8)>,
    pub boxes: Vec<(Vector, Vector, u8)>,
    pub vertices: Vec<Vector>,
    pub triangles: Vec<[u32; 3]>,
    pub triangle_surfaces: Vec<u8>,
}

pub fn described_sphere(radius: f32, offset: Vector, surface: u8) -> Built {
    placed(SharedShape::ball(radius.max(MINIMUM_HALF_EXTENT)), Pose::from_translation(offset), surface)
}

pub fn described_box(size: Vector, offset: Vector, surface: u8) -> Built {
    let half = (size * 0.5).abs().max(Vector::splat(MINIMUM_HALF_EXTENT));

    placed(SharedShape::cuboid(half.x, half.y, half.z), Pose::from_translation(offset), surface)
}

pub fn cylinder(half_height: f32, radius: f32, axis: Axis, offset: Vector, surface: u8) -> Built {
    let shape = SharedShape::cylinder(half_height.max(MINIMUM_HALF_EXTENT), radius.max(MINIMUM_HALF_EXTENT));

    placed(shape, Pose::from_parts(offset, axis.rotation()), surface)
}

/// A person standing: a capsule along Z.
pub fn upright_capsule(half_height: f32, radius: f32, surface: u8) -> Built {
    placed(SharedShape::capsule_z(half_height, radius), Pose::IDENTITY, surface)
}

fn placed(shape: SharedShape, local: Pose, surface: u8) -> Built {
    Built { shape, local, surfaces: Surfaces::One(surface) }
}

/// What a map piece of the model is made of: its spheres and boxes in one
/// shape and its triangles in another, either missing when it has none.
pub fn static_model(model: &ModelParts) -> Vec<Built> {
    joined(convex_parts(model)).into_iter().chain(mesh(model)).collect()
}

fn convex_parts(model: &ModelParts) -> Vec<Built> {
    let spheres = model.spheres.iter().filter(|sphere| sphere.1 > 0.0).map(sphere_part);

    spheres.chain(model.boxes.iter().map(box_part)).collect()
}

fn sphere_part(&(centre, radius, surface): &(Vector, f32, u8)) -> Built {
    placed(SharedShape::ball(radius), Pose::from_translation(centre), surface)
}

fn box_part(&(low, high, surface): &(Vector, Vector, u8)) -> Built {
    described_box(high - low, (low + high) * 0.5, surface)
}

fn joined(mut parts: Vec<Built>) -> Option<Built> {
    match parts.len() {
        0 => None,
        1 => parts.pop(),
        _ => Some(Built {
            surfaces: Surfaces::Each(parts.iter().map(|part| part.surfaces.of(0)).collect()),
            shape: SharedShape::compound(parts.into_iter().map(|part| (part.local, part.shape)).collect()),
            local: Pose::IDENTITY,
        }),
    }
}

fn mesh(model: &ModelParts) -> Option<Built> {
    if model.triangles.is_empty() {
        return None;
    }

    let shape = SharedShape::trimesh_with_flags(model.vertices.clone(), model.triangles.clone(), TriMeshFlags::FIX_INTERNAL_EDGES_TWO_SIDED).ok()?;

    Some(Built { shape, local: Pose::IDENTITY, surfaces: Surfaces::Each(model.triangle_surfaces.clone().into()) })
}

/// The shape of a moving object of the model: its one sphere or box, or the
/// hull of all its points, or their bounding box when they make no hull.
pub fn dynamic_model(model: &ModelParts) -> Option<Built> {
    if model.triangles.is_empty() && model.spheres.len() + model.boxes.len() == 1 {
        return lone_part(model);
    }

    let points = all_points(model);

    if points.len() < 4 {
        return None;
    }

    let surface = first_surface(model);
    let hull = SharedShape::convex_hull(&points).filter(has_volume);

    Some(hull.map_or_else(|| bounding_box(&points, surface), |hull| placed(hull, Pose::IDENTITY, surface)))
}

fn lone_part(model: &ModelParts) -> Option<Built> {
    let sphere = model.spheres.first().map(|&(centre, radius, surface)| described_sphere(radius, centre, surface));

    sphere.or_else(|| model.boxes.first().map(box_part))
}

fn all_points(model: &ModelParts) -> Vec<Vector> {
    let corners = model.boxes.iter().flat_map(|&(low, high, _)| (0..8).map(move |corner| Vector::new(pick(corner & 1, low.x, high.x), pick(corner & 2, low.y, high.y), pick(corner & 4, low.z, high.z))));
    let extremes = model.spheres.iter().flat_map(|&(centre, radius, _)| [Vector::X, Vector::Y, Vector::Z].into_iter().flat_map(move |axis| [centre + axis * radius, centre - axis * radius]));

    model.vertices.iter().copied().chain(corners).chain(extremes).collect()
}

fn pick(bit: i32, low: f32, high: f32) -> f32 {
    if bit != 0 { high } else { low }
}

fn has_volume(hull: &SharedShape) -> bool {
    hull.mass_properties(1.0).mass() > f32::EPSILON
}

fn bounding_box(points: &[Vector], surface: u8) -> Built {
    let low = points.iter().copied().reduce(Vector::min).unwrap_or(Vector::ZERO);
    let high = points.iter().copied().reduce(Vector::max).unwrap_or(Vector::ZERO);

    described_box(high - low, (low + high) * 0.5, surface)
}

fn first_surface(model: &ModelParts) -> u8 {
    model.triangle_surfaces.first().or(model.boxes.first().map(|part| &part.2)).or(model.spheres.first().map(|part| &part.2)).copied().unwrap_or(0)
}

/// How much room the solid parts of a shape take; a mesh encloses none.
pub fn volume(forms: &[Built]) -> f32 {
    forms.iter().filter(|form| form.shape.as_trimesh().is_none()).map(|form| form.shape.mass_properties(1.0).mass()).sum()
}

/// How far a shape reaches from its centre: half the diagonal of the box
/// around it.
pub fn reach(forms: &[Built]) -> f32 {
    let boxes = forms.iter().map(|form| form.shape.compute_aabb(&form.local));

    boxes.reduce(|one, other| one.merged(&other)).map_or(0.0, |bounds| bounds.half_extents().length())
}
