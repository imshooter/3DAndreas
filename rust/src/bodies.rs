use crate::filter::Tag;
use crate::queries::Reach;
use crate::world::{BodyId, Core, Motion, GONE};
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::query::{self, ShapeCastOptions};
use rapier3d::prelude::*;

/// How far around a body waking reaches, as Jolt's `ActivateBodiesInAABox`
/// was given it.
const WAKE_MARGIN: f32 = 0.1;

/// A hit stops a sweep only when the motion heads into it at least this much,
/// so what a body slides along does not.
const GRAZE_COSINE: f32 = 0.1;

impl Motion {
    fn body_type(self) -> RigidBodyType {
        match self {
            Motion::Static => RigidBodyType::Fixed,
            Motion::Kinematic => RigidBodyType::KinematicPositionBased,
            Motion::Dynamic => RigidBodyType::Dynamic,
        }
    }
}

/// The box a body fills in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub low: Vector,
    pub high: Vector,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Velocity {
    pub linear: Vector,
    pub angular: Vector,
}

impl Core {
    /// A body still in the world, not one removed and waiting to leave.
    pub(crate) fn body(&self, id: BodyId) -> Option<&RigidBody> {
        self.physics.bodies.get(id.0).filter(|body| body.user_data != GONE)
    }

    pub(crate) fn body_mut(&mut self, id: BodyId) -> Option<&mut RigidBody> {
        self.physics.bodies.get_mut(id.0).filter(|body| body.user_data != GONE)
    }

    pub fn pose(&self, id: BodyId) -> Option<Pose> {
        self.body(id).map(|body| *body.position())
    }

    pub fn set_pose(&mut self, id: BodyId, pose: Pose, wake: bool) {
        if let Some(body) = self.body_mut(id) {
            body.set_position(pose, wake);
            self.index_body(id);
        }
    }

    pub fn velocity(&self, id: BodyId) -> Option<Velocity> {
        self.body(id).map(|body| Velocity { linear: body.linvel(), angular: body.angvel() })
    }

    pub fn set_linear_velocity(&mut self, id: BodyId, linear: Vector, wake: bool) {
        if let Some(body) = self.body_mut(id) {
            body.set_linvel(linear, wake);
        }
    }

    pub fn set_angular_velocity(&mut self, id: BodyId, angular: Vector, wake: bool) {
        if let Some(body) = self.body_mut(id) {
            body.set_angvel(angular, wake);
        }
    }

    pub fn center_of_mass(&self, id: BodyId) -> Option<Vector> {
        self.body(id).map(RigidBody::center_of_mass)
    }

    /// Whether a body moves under the simulation now: a static one never does.
    pub fn is_awake(&self, id: BodyId) -> bool {
        self.body(id).is_some_and(|body| body.is_dynamic_or_kinematic() && !body.is_sleeping())
    }

    pub fn wake(&mut self, id: BodyId) {
        if let Some(body) = self.body_mut(id) {
            body.wake_up(true);
        }
    }

    /// Stops a body dead and lets it sleep until something wakes it.
    pub fn sleep(&mut self, id: BodyId) {
        if let Some(body) = self.body_mut(id) {
            body.set_linvel(Vector::ZERO, false);
            body.set_angvel(Vector::ZERO, false);
            body.sleep();
        }
    }

    /// Turns a body static, kinematic or dynamic; a static one stops dead.
    pub fn set_motion(&mut self, id: BodyId, motion: Motion) {
        if let Some(body) = self.body_mut(id) {
            body.set_body_type(motion.body_type(), true);
        }
    }

    /// Where a kinematic body is to be at the end of the next step.
    pub fn move_kinematic(&mut self, id: BodyId, pose: Pose) {
        if let Some(body) = self.body_mut(id) {
            body.set_next_kinematic_position(pose);
        }
    }

    pub fn apply_impulse(&mut self, id: BodyId, impulse: Vector) {
        if let Some(body) = self.body_mut(id) {
            body.apply_impulse(impulse, true);
        }
    }

    /// Keeps a body at its height while it still moves and turns otherwise.
    pub fn set_planar(&mut self, id: BodyId, planar: bool) {
        if let Some(body) = self.body_mut(id) {
            body.set_enabled_translations(true, true, !planar, true);
        }
    }

    pub fn set_gravity_scale(&mut self, id: BodyId, scale: f32) {
        if let Some(body) = self.body_mut(id) {
            body.set_gravity_scale(scale, true);
        }
    }

    pub fn set_damping(&mut self, id: BodyId, linear: f32, angular: f32) {
        if let Some(body) = self.body_mut(id) {
            body.set_linear_damping(linear);
            body.set_angular_damping(angular);
        }
    }

    pub fn set_friction(&mut self, id: BodyId, friction: f32) {
        self.each_collider(id, |collider| collider.set_friction(friction));
    }

    pub fn set_restitution(&mut self, id: BodyId, restitution: f32) {
        self.each_collider(id, |collider| collider.set_restitution(restitution));
    }

    pub(crate) fn each_collider(&mut self, id: BodyId, mut change: impl FnMut(&mut Collider)) {
        let physics = &mut self.physics;
        let Some(body) = physics.bodies.get(id.0) else { return };

        for &collider in body.colliders() {
            change(&mut physics.colliders[collider]);
        }
    }

    pub fn bounds(&self, id: BodyId) -> Option<Bounds> {
        self.bounds_of(self.body(id)?.colliders()).map(|aabb| Bounds { low: aabb.mins, high: aabb.maxs })
    }

    fn bounds_of(&self, colliders: &[ColliderHandle]) -> Option<Aabb> {
        let boxes = colliders.iter().filter_map(|&collider| self.physics.colliders.get(collider));

        boxes.map(Collider::compute_aabb).reduce(|one, other| one.merged(&other))
    }

    /// Wakes every body touching or resting on one, as when it leaves.
    pub fn wake_around(&mut self, id: BodyId) {
        if let Some(bounds) = self.body(id).and_then(|body| self.bounds_of(body.colliders())) {
            self.wake_in(bounds.loosened(WAKE_MARGIN));
        }
    }

    /// Wakes every body touching or resting on a map piece.
    pub fn wake_around_piece(&mut self, placement: u32) {
        if let Some(bounds) = self.bounds_of(self.piece(placement)) {
            self.wake_in(bounds.loosened(WAKE_MARGIN));
        }
    }

    fn wake_in(&mut self, area: Aabb) {
        let pipeline = self.physics.query_pipeline();
        let found: Vec<RigidBodyHandle> = pipeline.intersect_aabb_conservative(area).filter(|(_, collider)| collider.user_data != GONE).filter_map(|(_, collider)| collider.parent()).collect();

        for handle in found {
            self.physics.bodies[handle].wake_up(true);
        }
    }

    /// The share of a motion a body can make before it runs into something
    /// it collides with, 1 when nothing is in the way.
    pub fn sweep_body(&self, id: BodyId, motion: Vector) -> f32 {
        let Some(body) = self.body(id) else { return 1.0 };
        let Some(tag) = Tag::unpack(body.user_data) else { return 1.0 };

        let Some(sweep) = Sweep::along(motion) else { return 1.0 };
        let reach = Reach { flags: tag.collides, context: tag.context, ignore: [Some(id), None] };

        body.colliders().iter().map(|&collider| self.sweep_collider(&self.physics.colliders[collider], &sweep, &reach)).fold(1.0, f32::min)
    }

    fn sweep_collider(&self, mover: &Collider, sweep: &Sweep, reach: &Reach) -> f32 {
        let start = mover.compute_aabb();
        let path = Aabb::new(start.mins.min(start.mins + sweep.motion), start.maxs.max(start.maxs + sweep.motion));
        let admitted = |_: ColliderHandle, collider: &Collider| reach.admits(collider, &self.map);
        let pipeline = self.physics.query_pipeline_with_filter(QueryFilter::default().predicate(&admitted));

        pipeline.intersect_aabb_conservative(path).map(|(_, other)| sweep.against(mover, other, &path)).fold(1.0, f32::min)
    }
}

/// A motion that goes somewhere, and the way it heads.
struct Sweep {
    motion: Vector,
    heading: Vector,
}

impl Sweep {
    fn along(motion: Vector) -> Option<Sweep> {
        (motion.length_squared() > 1e-12).then(|| Sweep { motion, heading: motion.normalize() })
    }

    /// Each part of a mesh or compound is met on its own, as Jolt reports
    /// them, so the ground a body slides on hides no wall of the same model.
    fn against(&self, mover: &Collider, other: &Collider, path: &Aabb) -> f32 {
        let Some(composite) = other.shape().as_composite_shape() else { return self.share(mover, other.position(), other.shape()) };
        let local = path.transform_by(&other.position().inverse());
        let mut share = 1.0_f32;

        for part in composite.bvh().intersect_aabb(&local) {
            composite.map_part_at(part, &mut |placed, shape, _| {
                let pose = placed.map_or(*other.position(), |placed| *other.position() * *placed);

                share = share.min(self.share(mover, &pose, shape));
            });
        }

        share
    }

    fn share(&self, mover: &Collider, pose: &Pose, shape: &dyn Shape) -> f32 {
        let options = ShapeCastOptions { max_time_of_impact: 1.0, compute_impact_geometry_on_penetration: true, ..ShapeCastOptions::default() };
        let hit = query::cast_shapes(mover.position(), self.motion, mover.shape(), pose, Vector::ZERO, shape, options);

        match hit {
            Ok(Some(hit)) if self.heads_into(mover.rotation() * hit.normal1) => hit.time_of_impact,
            _ => 1.0,
        }
    }

    fn heads_into(&self, axis: Vector) -> bool {
        axis.length_squared() > 1e-12 && self.heading.dot(axis.normalize()) > GRAZE_COSINE
    }
}
