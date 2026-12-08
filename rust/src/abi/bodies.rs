use super::shapes::ShapeRef;
use super::{turn, vector, Engine, Numbered};
use crate::filter::{Context, Kind, Tag};
use crate::math::Pose;
use crate::water::Water;
use crate::world::{BodyId, BodySpec, Layer, Motion};
use rapier3d::prelude::RigidBodyHandle;

/// A body the component holds a number for, `NONE` for no body. A body made
/// after one is removed never gets its number.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BodyRef(u64);

impl BodyRef {
    pub const NONE: BodyRef = BodyRef(0);

    pub(crate) fn of(id: BodyId) -> BodyRef {
        let (index, generation) = id.0.into_raw_parts();

        BodyRef(((generation as u64) << 32 | index as u64).wrapping_add(1))
    }

    /// The body, or one that is never there for `NONE`.
    pub(crate) fn id(self) -> BodyId {
        let handle = self.0.checked_sub(1).map_or(RigidBodyHandle::invalid(), |raw| RigidBodyHandle::from_raw_parts(raw as u32, (raw >> 32) as u32));

        BodyId(handle)
    }
}

/// What a body is for the filter: its kind, the number the component knows it
/// by, the kinds it collides with, and its world and interior (negative for
/// every one).
#[repr(C)]
pub struct TagFields {
    pub kind: u8,
    pub index: u32,
    pub collides: u8,
    pub world: i32,
    pub interior: i32,
}

impl TagFields {
    fn tag(&self) -> Option<Tag> {
        Some(Tag { kind: Kind::of(self.kind)?, index: self.index, collides: self.collides, context: Context::of(self.world, self.interior) })
    }
}

/// A body to make; `motion` 0 static, 1 kinematic, 2 dynamic; `layer` 0
/// static, 1 moving, 2 player; a `mass` of zero lets the shape decide it.
#[repr(C)]
pub struct BodyFields {
    pub tag: TagFields,
    pub motion: u8,
    pub layer: u8,
    pub sensor: bool,
    pub position: [f32; 3],
    pub rotation: [f32; 4],
    pub shape: ShapeRef,
    pub mass: f32,
    pub friction: f32,
    pub restitution: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub gravity_scale: f32,
    pub ccd: bool,
    pub can_sleep: bool,
    pub rotates: bool,
}

/// A body, or `NONE` when its kind, motion, layer or shape is unknown.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_add_body(engine: &mut Engine, fields: &BodyFields) -> BodyRef {
    let (Some(tag), Some(motion), Some(layer), Some(forms)) = (fields.tag.tag(), Motion::numbered(fields.motion), Layer::numbered(fields.layer), engine.shapes.get(fields.shape)) else { return BodyRef::NONE };
    let spec = BodySpec {
        tag,
        motion,
        layer,
        sensor: fields.sensor,
        pose: Pose::from_parts(vector(&fields.position), turn(&fields.rotation)),
        forms: forms.to_vec(),
        mass: fields.mass,
        friction: fields.friction,
        restitution: fields.restitution,
        linear_damping: fields.linear_damping,
        angular_damping: fields.angular_damping,
        gravity_scale: fields.gravity_scale,
        ccd: fields.ccd,
        can_sleep: fields.can_sleep,
        rotates: fields.rotates,
    };

    BodyRef::of(engine.core.add_body(spec))
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_remove_body(engine: &mut Engine, body: BodyRef) {
    engine.core.remove_body(body.id());
}

/// The kind, number, collisions, world and interior of a body from now on.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_body_tag(engine: &mut Engine, body: BodyRef, fields: &TagFields) {
    if let Some(tag) = fields.tag() {
        engine.core.set_tag(body.id(), tag);
    }
}

/// Where a body is and how it is turned, as x, y, z, w.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PoseRecord {
    pub position: [f32; 3],
    pub rotation: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VelocityRecord {
    pub linear: [f32; 3],
    pub angular: [f32; 3],
}

/// The box a body fills in the world.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoundsRecord {
    pub low: [f32; 3],
    pub high: [f32; 3],
}

/// Writes what was found, false when there was nothing.
fn write<T>(found: Option<T>, output: &mut T) -> bool {
    found.map(|value| *output = value).is_some()
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_body_pose(engine: &Engine, body: BodyRef, output: &mut PoseRecord) -> bool {
    write(engine.core.pose(body.id()).map(|pose| PoseRecord { position: pose.translation.to_array(), rotation: pose.rotation.to_array() }), output)
}

/// Puts a body somewhere, turns it or both, keeping what is not given.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_body_pose(engine: &mut Engine, body: BodyRef, position: Option<&[f32; 3]>, rotation: Option<&[f32; 4]>, wake: bool) {
    let Some(current) = engine.core.pose(body.id()) else { return };
    let pose = Pose::from_parts(position.map_or(current.translation, vector), rotation.map_or(current.rotation, turn));

    engine.core.set_pose(body.id(), pose, wake);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_body_velocity(engine: &Engine, body: BodyRef, output: &mut VelocityRecord) -> bool {
    write(engine.core.velocity(body.id()).map(|velocity| VelocityRecord { linear: velocity.linear.to_array(), angular: velocity.angular.to_array() }), output)
}

/// Sets how fast a body moves, turns or both, keeping what is not given,
/// waking it when `wake` is set.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_body_velocity(engine: &mut Engine, body: BodyRef, linear: Option<&[f32; 3]>, angular: Option<&[f32; 3]>, wake: bool) {
    if let Some(linear) = linear {
        engine.core.set_linear_velocity(body.id(), vector(linear), wake);
    }

    if let Some(angular) = angular {
        engine.core.set_angular_velocity(body.id(), vector(angular), wake);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_body_center_of_mass(engine: &Engine, body: BodyRef, output: &mut [f32; 3]) -> bool {
    write(engine.core.center_of_mass(body.id()).map(|centre| centre.to_array()), output)
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_body_bounds(engine: &Engine, body: BodyRef, output: &mut BoundsRecord) -> bool {
    write(engine.core.bounds(body.id()).map(|bounds| BoundsRecord { low: bounds.low.to_array(), high: bounds.high.to_array() }), output)
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_apply_impulse(engine: &mut Engine, body: BodyRef, impulse: &[f32; 3]) {
    engine.core.apply_impulse(body.id(), vector(impulse));
}

/// Pushes a body through the next step only.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_add_force(engine: &mut Engine, body: BodyRef, force: &[f32; 3]) {
    engine.core.add_force(body.id(), vector(force));
}

/// Turns a body static (0), kinematic (1) or dynamic (2); other numbers do nothing.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_body_motion(engine: &mut Engine, body: BodyRef, motion: u8) {
    if let Some(motion) = Motion::numbered(motion) {
        engine.core.set_motion(body.id(), motion);
    }
}

/// Where a kinematic body is to be at the end of the next step.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_move_kinematic(engine: &mut Engine, body: BodyRef, position: &[f32; 3], rotation: &[f32; 4]) {
    engine.core.move_kinematic(body.id(), Pose::from_parts(vector(position), turn(rotation)));
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_planar(engine: &mut Engine, body: BodyRef, planar: bool) {
    engine.core.set_planar(body.id(), planar);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_gravity_scale(engine: &mut Engine, body: BodyRef, scale: f32) {
    engine.core.set_gravity_scale(body.id(), scale);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_damping(engine: &mut Engine, body: BodyRef, linear: f32, angular: f32) {
    engine.core.set_damping(body.id(), linear, angular);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_friction(engine: &mut Engine, body: BodyRef, friction: f32) {
    engine.core.set_friction(body.id(), friction);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_set_restitution(engine: &mut Engine, body: BodyRef, restitution: f32) {
    engine.core.set_restitution(body.id(), restitution);
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_wake_body(engine: &mut Engine, body: BodyRef) {
    engine.core.wake(body.id());
}

/// Stops a body dead and lets it sleep until something wakes it.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_sleep_body(engine: &mut Engine, body: BodyRef) {
    engine.core.sleep(body.id());
}

/// Whether a body moves under the simulation now; a static one never does.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_is_awake(engine: &Engine, body: BodyRef) -> bool {
    engine.core.is_awake(body.id())
}

/// Wakes every body touching or resting on one, as when it leaves.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_wake_around_body(engine: &mut Engine, body: BodyRef) {
    engine.core.wake_around(body.id());
}

/// The share of a motion a body can make before it runs into something it
/// collides with, 1 when nothing is in the way.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_sweep_body(engine: &Engine, body: BodyRef, motion: &[f32; 3]) -> f32 {
    engine.core.sweep_body(body.id(), vector(motion))
}

/// Lifts and drags a body through the next step by the share of it under the
/// water. False when none of it is under.
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_float_body(engine: &mut Engine, body: BodyRef, water: &Water, elapsed: f32) -> bool {
    engine.core.float(body.id(), water, elapsed)
}
