use crate::world::{BodyId, Core};
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::prelude::*;

/// Round shapes are cut into this many slices around to measure them.
const SLICES: u32 = 16;

/// The water under a body and how it holds it: a buoyancy of 1 keeps the body
/// where it is under water, more floats it, less lets it sink; the drags are
/// Jolt's.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Water {
    pub level: f32,
    pub buoyancy: f32,
    pub linear_drag: f32,
    pub angular_drag: f32,
}

/// The volume of a body, the share of it under a level and the centre of that
/// share, measured from the body's centre of mass.
#[derive(Clone, Copy, Debug)]
pub struct Immersion {
    pub total: f32,
    pub submerged: f32,
    pub centre: Vector,
}

type Outline = (Vec<Vector>, Vec<[u32; 3]>);

impl Core {
    /// Lifts and drags a body through the next step by the share of it under
    /// the water, as Jolt's `ApplyBuoyancyImpulse` does, but as forces that
    /// meet gravity in every substep, and without waking it, so a body at rest
    /// in the water can sleep. False when none of it is under.
    pub fn float(&mut self, id: BodyId, water: &Water, elapsed: f32) -> bool {
        let Some(immersion) = self.immersion(id, water.level) else { return false };
        let size = self.local_size(id);
        let gravity = self.physics.gravity;
        let body = &self.physics.bodies[id.0];
        let density = water.buoyancy * body.mass() / immersion.total;
        let lift = -density * immersion.submerged * body.gravity_scale() * gravity;
        let drag = drag(body, &immersion, water.linear_drag * density, size, elapsed);
        let turn = turn_drag(body, &immersion, water.angular_drag, size, elapsed);
        let centre = body.center_of_mass() + immersion.centre;
        let Some(body) = self.pushed(id) else { return false };

        body.add_torque(turn / elapsed, false);
        body.add_force_at_point(lift + drag / elapsed, centre, false);
        true
    }

    /// The share of a body under a level, none when it is all above.
    pub fn immersion(&self, id: BodyId, level: f32) -> Option<Immersion> {
        let body = self.body(id)?;
        let origin = body.center_of_mass();
        let mut tally = Tally::default();

        for &collider in body.colliders() {
            let collider = &self.physics.colliders[collider];

            tally.add_shape(&(Pose::from_translation(-origin) * *collider.position()), collider.shape(), level - origin.z);
        }

        tally.immersion()
    }

    fn local_size(&self, id: BodyId) -> Vector {
        let body = &self.physics.bodies[id.0];
        let boxes = body.colliders().iter().map(|&collider| &self.physics.colliders[collider]);
        let bounds = boxes.map(|collider| collider.shape().compute_aabb(collider.position_wrt_parent().unwrap_or(&Pose::IDENTITY))).reduce(|one, other| one.merged(&other));

        bounds.map_or(Vector::ZERO, |bounds| bounds.extents())
    }
}

/// Quadratic drag on the flow past the centre of the share under water, over
/// the face of the body it meets, never more than stops the body.
fn drag(body: &RigidBody, immersion: &Immersion, strength: f32, size: Vector, elapsed: f32) -> Vector {
    let flow = -body.velocity_at_point(body.center_of_mass() + immersion.centre);
    let speed = flow.length();

    if speed * speed <= 1e-12 {
        return Vector::ZERO;
    }

    let faces = Vector::new(size.y * size.z, size.z * size.x, size.x * size.y);
    let area = (body.rotation().inverse() * flow).abs().dot(faces) / speed;
    let impulse = (0.5 * strength * area * elapsed * speed) * flow;

    impulse * held_to(impulse / body.mass(), body.linvel())
}

/// Drag on the turning of a body by its share under water and its mean width.
fn turn_drag(body: &RigidBody, immersion: &Immersion, strength: f32, size: Vector, elapsed: f32) -> Vector {
    let width = size.abs().element_sum() / 3.0;
    let impulse = (-strength * immersion.submerged / immersion.total * elapsed * width * width * body.mass()) * body.angvel();
    let change = body.mass_properties().effective_world_inv_inertia * impulse;

    impulse * held_to(change, body.angvel())
}

/// The scale that keeps a change of velocity from reversing it.
fn held_to(change: Vector, current: Vector) -> f32 {
    let (change, current) = (change.length_squared(), current.length_squared());

    if change > current { (current / change).sqrt() } else { 1.0 }
}

/// The surface of a convex shape as triangles wound outwards, round ones cut
/// into slices, a compound through its parts.
fn outline(shape: &dyn Shape) -> Option<Outline> {
    match shape.as_typed_shape() {
        TypedShape::Ball(ball) => Some(ball.to_trimesh(SLICES, SLICES / 2)),
        TypedShape::Cuboid(cuboid) => Some(cuboid.to_trimesh()),
        TypedShape::Cylinder(cylinder) => Some(cylinder.to_trimesh(SLICES)),
        TypedShape::Capsule(capsule) => Some(capsule.to_trimesh(SLICES, SLICES / 2)),
        TypedShape::ConvexPolyhedron(hull) => Some(hull.to_trimesh()),
        _ => None,
    }
}

/// Volumes of closed surfaces summed as tetrahedra from a point on the level:
/// the cut a level makes lies in the level and so adds nothing, and the part
/// of each triangle under it is all the share under needs.
#[derive(Default)]
struct Tally {
    total: f32,
    submerged: f32,
    moment: Vector,
}

impl Tally {
    fn add_shape(&mut self, pose: &Pose, shape: &dyn Shape, level: f32) {
        if let Some(compound) = shape.as_compound() {
            for (part, shape) in compound.shapes() {
                self.add_shape(&(*pose * *part), shape.as_ref(), level);
            }
        } else if let Some((points, triangles)) = outline(shape) {
            let placed: Vec<Vector> = points.into_iter().map(|point| pose.transform_point(point)).collect();

            self.add_surface(&placed, &triangles, level);
        }
    }

    fn add_surface(&mut self, points: &[Vector], triangles: &[[u32; 3]], level: f32) {
        let apex = Vector::new(0.0, 0.0, level);

        for triangle in triangles {
            let corners = triangle.map(|corner| points[corner as usize]);
            let under = below(corners, level);

            self.total += tetrahedron(apex, corners).0;

            for fan in 1..under.len().saturating_sub(1) {
                let (volume, centre) = tetrahedron(apex, [under[0], under[fan], under[fan + 1]]);

                self.submerged += volume;
                self.moment += centre * volume;
            }
        }
    }

    fn immersion(&self) -> Option<Immersion> {
        (self.submerged > 0.0).then(|| Immersion { total: self.total, submerged: self.submerged, centre: self.moment / self.submerged })
    }
}

/// The part of a triangle under a level, up to four corners.
fn below(corners: [Vector; 3], level: f32) -> Vec<Vector> {
    let mut kept = Vec::with_capacity(4);

    for (index, &corner) in corners.iter().enumerate() {
        let next = corners[(index + 1) % 3];

        if corner.z <= level {
            kept.push(corner);
        }

        if (corner.z <= level) != (next.z <= level) {
            kept.push(corner.lerp(next, (level - corner.z) / (next.z - corner.z)));
        }
    }

    kept
}

fn tetrahedron(apex: Vector, [a, b, c]: [Vector; 3]) -> (f32, Vector) {
    let volume = (a - apex).dot((b - apex).cross(c - apex)) / 6.0;

    (volume, (apex + a + b + c) * 0.25)
}
