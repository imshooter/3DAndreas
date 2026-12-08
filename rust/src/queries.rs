use crate::filter::{Context, Kind, MapPieces, Tag, COLLIDE_MAP};
use crate::shapes::Built;
use crate::world::{BodyId, Core, Side};
use rapier3d::parry::query::ShapeCastOptions;
use rapier3d::prelude::*;

/// A ray that starts inside convex shapes may be cast again past each of them.
const PASSES: usize = 8;

/// Hits on one collider this close are one crossing, as where a ray runs
/// through the edge two triangles share.
const SAME_CROSSING: f32 = 1e-4;

/// What a query may meet: the kinds of its collide bits, a world and an
/// interior (-1 for every one), and up to two bodies it passes through.
#[derive(Clone, Copy)]
pub struct Reach {
    pub flags: u8,
    pub context: Context,
    pub ignore: [Option<BodyId>; 2],
}

impl Reach {
    pub(crate) fn admits(&self, collider: &Collider, map: &MapPieces) -> bool {
        let Some(tag) = Tag::unpack(collider.user_data) else { return false };

        collider.is_enabled() && !collider.is_sensor() && !self.ignores(collider.parent()) && self.flags & tag.kind.bit() != 0 && self.sees(tag, map)
    }

    fn ignores(&self, body: Option<RigidBodyHandle>) -> bool {
        body.is_some() && self.ignore.contains(&body.map(BodyId))
    }

    fn sees(&self, tag: Tag, map: &MapPieces) -> bool {
        match tag.kind {
            Kind::Map => map.sees(tag, self.context),
            _ => self.context.matches(tag.context),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub tag: Tag,
    pub id: Option<BodyId>,
    pub point: Vector,
    pub normal: Vector,
    pub surface: u8,
    pub fraction: f32,
    pub back: bool,
}

impl Core {
    /// The first thing between two points. Triangles meet the ray from both
    /// sides, and a convex shape or part the ray starts in is passed through.
    pub fn cast_ray(&self, from: Vector, to: Vector, reach: &Reach) -> Option<Hit> {
        let segment = Segment::between(from, to)?;
        let mut passed = Vec::new();
        let mut nearest: Option<(ColliderHandle, RayIntersection)> = None;

        for _ in 0..PASSES {
            let reached = segment.until(nearest.map_or(segment.length, |(_, hit)| hit.time_of_impact));
            let admitted = |handle: ColliderHandle, collider: &Collider| !passed.contains(&handle) && reach.admits(collider, &self.map);
            let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));
            let Some((handle, hit)) = pipeline.cast_ray_and_get_normal(&reached.ray, reached.length, true) else { break };

            if !self.starts_inside(handle, &hit) {
                nearest = Some((handle, hit));
                break;
            }

            nearest = crossings(&self.physics.colliders[handle], &reached).into_iter().map(|hit| (handle, hit)).next().or(nearest);
            passed.push(handle);
        }

        nearest.map(|(handle, hit)| self.describe(handle, &segment, &hit))
    }

    /// Everything between two points, nearest first: each triangle of a mesh
    /// and each part of a compound it crosses, as Jolt lists them.
    pub fn cast_ray_all(&self, from: Vector, to: Vector, reach: &Reach, limit: usize) -> Vec<Hit> {
        let Some(segment) = Segment::between(from, to) else { return Vec::new() };
        let admitted = |_: ColliderHandle, collider: &Collider| reach.admits(collider, &self.map);
        let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));
        let crossed = pipeline.intersect_ray(segment.ray, segment.length, true).flat_map(|(handle, collider, _)| crossings(collider, &segment).into_iter().map(move |hit| (handle, hit)));
        let mut hits: Vec<Hit> = crossed.map(|(handle, hit)| self.describe(handle, &segment, &hit)).collect();

        hits.sort_by(|first, second| first.fraction.total_cmp(&second.fraction));
        hits.truncate(limit);
        hits
    }

    /// The first thing a sphere meets moving between two points.
    pub fn sweep_sphere(&self, radius: f32, from: Vector, to: Vector, reach: &Reach) -> Option<Hit> {
        let admitted = |_: ColliderHandle, collider: &Collider| reach.admits(collider, &self.map);
        let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));
        let options = ShapeCastOptions { max_time_of_impact: 1.0, compute_impact_geometry_on_penetration: true, ..ShapeCastOptions::default() };
        let (handle, hit) = pipeline.cast_shape(&Pose::from_translation(from), to - from, &Ball::new(radius), options)?;
        let tag = Tag::unpack(self.physics.colliders[handle].user_data)?;
        let centre = from.lerp(to, hit.time_of_impact);
        let surface = self.surface_toward(handle, centre, hit.witness1, radius);

        Some(Hit { tag, id: self.physics.colliders[handle].parent().map(BodyId), point: hit.witness1, normal: hit.normal1, surface, fraction: hit.time_of_impact, back: false })
    }

    /// The surface of the part of a collider found from a point toward one on
    /// it, for queries that report no part.
    fn surface_toward(&self, handle: ColliderHandle, from: Vector, to: Vector, reach: f32) -> u8 {
        let toward = Segment::between(from, to).map(|segment| segment.until(reach * 2.0));
        let found = toward.and_then(|segment| crossings(&self.physics.colliders[handle], &segment).first().map(|hit| hit.subshape));

        self.surface_of(handle, found.unwrap_or(0))
    }

    /// Each body or map piece a shape placed at a pose overlaps, once.
    pub fn overlap(&self, forms: &[Built], pose: Pose, reach: &Reach) -> Vec<Side> {
        let admitted = |_: ColliderHandle, collider: &Collider| reach.admits(collider, &self.map);
        let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));
        let touched = forms.iter().flat_map(|form| pipeline.intersect_shape(pose * form.local, form.shape.as_ref()));
        let mut found: Vec<Side> = Vec::new();

        for side in touched.filter_map(|(_, collider)| Some(Side { tag: Tag::unpack(collider.user_data)?, id: collider.parent().map(BodyId) })) {
            if !found.contains(&side) {
                found.push(side);
            }
        }

        found
    }

    /// Whether a point lies inside a sphere or box of the map, never a mesh,
    /// which encloses nothing.
    pub fn in_solid_map(&self, point: Vector, reach: &Reach) -> bool {
        let map = Reach { flags: COLLIDE_MAP, ..*reach };
        let admitted = |_: ColliderHandle, collider: &Collider| map.admits(collider, &self.map) && collider.shape().as_trimesh().is_none();
        let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));

        pipeline.intersect_point(point).next().is_some()
    }

    fn starts_inside(&self, handle: ColliderHandle, hit: &RayIntersection) -> bool {
        hit.time_of_impact == 0.0 && self.physics.colliders[handle].shape().as_trimesh().is_none()
    }

    fn describe(&self, handle: ColliderHandle, segment: &Segment, hit: &RayIntersection) -> Hit {
        let (ray, collider) = (segment.ray, &self.physics.colliders[handle]);
        let normal = if hit.normal.dot(ray.dir) > 0.0 { -hit.normal } else { hit.normal };
        let tag = Tag::unpack(collider.user_data).expect("every collider carries a tag");

        Hit {
            tag,
            id: collider.parent().map(BodyId),
            point: ray.point_at(hit.time_of_impact),
            normal,
            surface: self.surface_of(handle, hit.subshape),
            fraction: hit.time_of_impact / segment.length,
            back: behind_triangle(collider, hit.subshape, ray.dir),
        }
    }
}

/// Where a ray meets a collider, nearest first: each triangle or part of a
/// composite, leaving out the convex ones it starts inside.
fn crossings(collider: &Collider, segment: &Segment) -> Vec<RayIntersection> {
    let pose = collider.position();
    let Some(composite) = collider.shape().as_composite_shape() else { return outside(pose, collider.shape(), segment).into_iter().collect() };
    let local = segment.ray.inverse_transform_by(pose);
    let mut hits = Vec::new();

    for part in composite.bvh().leaves(|node| node.cast_ray(&local, segment.length) <= segment.length) {
        composite.map_part_at(part, &mut |placed, shape, _| {
            let at = placed.map_or(*pose, |placed| *pose * *placed);

            hits.extend(outside(&at, shape, segment).map(|hit| hit.with_subshape(part)));
        });
    }

    hits.sort_by(|first, second| first.time_of_impact.total_cmp(&second.time_of_impact));
    hits.dedup_by(|next, kept| next.time_of_impact - kept.time_of_impact <= SAME_CROSSING);
    hits
}

fn outside(pose: &Pose, shape: &dyn Shape, segment: &Segment) -> Option<RayIntersection> {
    shape.cast_ray_and_get_normal(pose, &segment.ray, segment.length, true).filter(|hit| hit.time_of_impact > 0.0 || shape.as_triangle().is_some())
}

/// A ray with a unit direction and the length it runs, never none.
#[derive(Clone, Copy)]
struct Segment {
    ray: Ray,
    length: f32,
}

impl Segment {
    fn between(from: Vector, to: Vector) -> Option<Segment> {
        let length = (to - from).length();

        (length > 0.0).then(|| Segment { ray: Ray::new(from, (to - from) / length), length })
    }

    fn until(self, length: f32) -> Segment {
        Segment { length, ..self }
    }
}

/// Whether a ray came at a triangle from the side its winding faces away from.
fn behind_triangle(collider: &Collider, subshape: u32, direction: Vector) -> bool {
    let Some(mesh) = collider.shape().as_trimesh() else { return false };
    let Some(normal) = mesh.triangle(subshape).normal() else { return false };

    (collider.rotation() * normal).dot(direction) > 0.0
}
