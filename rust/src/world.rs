use crate::filter::{Kind, MapPieces, Tag};
use crate::shapes::{Built, Surfaces};
use crate::sleep::Stillness;
use rapier3d::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::Mutex;

const MAP_FRICTION: f32 = 0.2;

/// Rapier's own sleep test always passes, so a body's sleep timer runs until
/// Jolt's test, `Stillness`, finds it moved.
const ALWAYS_STILL: f32 = f32::INFINITY;

/// The user data of a removed body and its colliders: no tag, so nothing meets,
/// finds or reports them while they wait to leave the world.
pub(crate) const GONE: u128 = 0;

/// Removed bodies leave together once this many wait or the first has waited
/// this many steps, since Rapier refits its whole tree in a step that removes
/// anything.
const LEAVING_BATCH: usize = 64;
const LEAVING_STEPS: u32 = 60;
const MAP_RESTITUTION: f32 = 1.0;

/// `colandreas` for a map from ColAndreas, whose pieces stand in every interior.
pub struct Settings {
    pub gravity: f32,
    pub contact_distance: f32,
    pub colandreas: bool,
}

impl Default for Settings {
    fn default() -> Settings {
        Settings { gravity: 9.81, contact_distance: 0.02, colandreas: false }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    Static,
    Kinematic,
    Dynamic,
}

/// Static shapes meet only moving ones, players meet only moving ones, and
/// moving ones meet everything.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Static,
    Moving,
    Player,
}

impl Layer {
    fn groups(self) -> InteractionGroups {
        let (member, filter) = match self {
            Layer::Static => (Group::GROUP_1, Group::GROUP_2),
            Layer::Moving => (Group::GROUP_2, Group::ALL),
            Layer::Player => (Group::GROUP_3, Group::GROUP_2),
        };

        InteractionGroups::new(member, filter, InteractionTestMode::And)
    }
}

/// A body to make. A mass of zero lets its shapes decide it.
pub struct BodySpec {
    pub tag: Tag,
    pub motion: Motion,
    pub layer: Layer,
    pub sensor: bool,
    pub pose: Pose,
    pub forms: Vec<Built>,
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

impl BodySpec {
    fn body(&self) -> RigidBody {
        let builder = match self.motion {
            Motion::Static => RigidBodyBuilder::fixed(),
            Motion::Kinematic => RigidBodyBuilder::kinematic_position_based(),
            Motion::Dynamic => RigidBodyBuilder::dynamic(),
        };

        let builder = builder
            .pose(self.pose)
            .linear_damping(self.linear_damping)
            .angular_damping(self.angular_damping)
            .gravity_scale(self.gravity_scale)
            .ccd_enabled(self.ccd)
            .can_sleep(self.can_sleep)
            .user_data(self.tag.pack());
        let mut body = if self.rotates { builder } else { builder.lock_rotations() }.build();

        if self.can_sleep {
            body.activation_mut().normalized_linear_threshold = ALWAYS_STILL;
        }

        body
    }

    fn collider(&self, form: &Built, share: f32, hooks: ActiveHooks) -> Collider {
        let builder = ColliderBuilder::new(form.shape.clone())
            .position(form.local)
            .sensor(self.sensor)
            .friction(self.friction)
            .restitution(self.restitution)
            .collision_groups(self.layer.groups())
            .user_data(self.tag.pack());

        let builder = tuned(builder, hooks);

        if self.mass > 0.0 { builder.mass(self.mass * share) } else { builder }.build()
    }
}

/// The settings every collider of 3DAndreas shares: Jolt's friction mean,
/// multiplied bounces and the events.
fn tuned(builder: ColliderBuilder, hooks: ActiveHooks) -> ColliderBuilder {
    builder
        .friction_combine_rule(CoefficientCombineRule::GeometricMean)
        .restitution_combine_rule(CoefficientCombineRule::Multiply)
        .active_hooks(hooks)
        .active_events(ActiveEvents::COLLISION_EVENTS)
}

const FILTERED: ActiveHooks = ActiveHooks::FILTER_CONTACT_PAIRS.union(ActiveHooks::FILTER_INTERSECTION_PAIR);

/// The filter sees only pairs with a collider that is not plain, since Rapier
/// never recycles the contacts of a pair it hooks.
fn hooks_for(map: &MapPieces, tag: Tag) -> ActiveHooks {
    if map.plain(tag) { ActiveHooks::empty() } else { FILTERED }
}

/// A body of the core, never the same as one made after it is removed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BodyId(pub(crate) RigidBodyHandle);

/// A body or map piece an event is about: what it is and, for a body, which
/// one, so a body made since in its place is not taken for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Side {
    pub tag: Tag,
    pub id: Option<BodyId>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Collision {
    pub body: Side,
    pub other: Side,
    pub point: Vector,
    pub speed: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crossing {
    pub zone: Side,
    pub body: Side,
    pub entered: bool,
}

/// What happened during the last step.
#[derive(Default)]
pub struct Events {
    pub collisions: Vec<Collision>,
    pub crossings: Vec<Crossing>,
    pub stops: Vec<Side>,
}

impl Events {
    fn clear(&mut self) {
        self.collisions.clear();
        self.crossings.clear();
        self.stops.clear();
    }
}

pub struct Core {
    pub(crate) physics: PhysicsWorld,
    pub(crate) map: MapPieces,
    events: Events,
    awake: HashSet<RigidBodyHandle>,
    surfaces: HashMap<ColliderHandle, Surfaces>,
    pieces: Vec<Vec<ColliderHandle>>,
    pushed: Vec<RigidBodyHandle>,
    leaving: Vec<RigidBodyHandle>,
    waited: u32,
    stillness: Vec<Option<Stillness>>,
}

impl Core {
    pub fn new(settings: Settings) -> Core {
        let mut physics = PhysicsWorld::new();

        physics.gravity = Vector::new(0.0, 0.0, -settings.gravity);
        physics.integration_parameters.normalized_prediction_distance = settings.contact_distance;

        Core { physics, map: MapPieces::new(settings.colandreas), events: Events::default(), awake: HashSet::new(), surfaces: HashMap::new(), pieces: Vec::new(), pushed: Vec::new(), leaving: Vec::new(), waited: 0, stillness: Vec::new() }
    }

    /// Pushes a body through the next step only, as Jolt's forces last.
    pub fn add_force(&mut self, id: BodyId, force: Vector) {
        if let Some(body) = self.pushed(id) {
            body.add_force(force, true);
        }
    }

    /// A body whose forces and torques end with the next step.
    pub(crate) fn pushed(&mut self, id: BodyId) -> Option<&mut RigidBody> {
        let body = self.physics.bodies.get_mut(id.0).filter(|body| body.user_data != GONE)?;

        self.pushed.push(id.0);
        Some(body)
    }

    fn release_pushed(&mut self) {
        for handle in self.pushed.drain(..) {
            if let Some(body) = self.physics.bodies.get_mut(handle) {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }
    }

    pub fn add_body(&mut self, spec: BodySpec) -> BodyId {
        let physics = &mut self.physics;
        let handle = physics.bodies.insert(spec.body());
        let share = 1.0 / spec.forms.len().max(1) as f32;
        let hooks = hooks_for(&self.map, spec.tag);

        for form in &spec.forms {
            let collider = physics.colliders.insert_with_parent(spec.collider(form, share, hooks), handle, &mut physics.bodies);

            self.surfaces.insert(collider, form.surfaces.clone());
        }

        self.index_body(BodyId(handle));
        self.keep_stillness(handle, &spec);
        BodyId(handle)
    }

    fn keep_stillness(&mut self, handle: RigidBodyHandle, spec: &BodySpec) {
        let at = handle.into_raw_parts().0 as usize;
        let body = &self.physics.bodies[handle];
        let bounds = spec.forms.iter().map(|form| form.shape.compute_aabb(&form.local)).reduce(|one, another| one.merged(&another));

        if at >= self.stillness.len() {
            self.stillness.resize_with(at + 1, || None);
        }

        self.stillness[at] = bounds.filter(|_| spec.can_sleep).map(|bounds| Stillness::new(bounds.half_extents(), body.center_of_mass(), *body.rotation()));
    }

    /// A map piece, which never moves, kept by its placement in place of any
    /// piece the placement had.
    pub fn add_piece(&mut self, tag: Tag, pose: Pose, forms: &[Built]) {
        let at = tag.index as usize;

        if at >= self.pieces.len() {
            self.pieces.resize(at + 1, Vec::new());
        }

        self.clear_piece(at);

        let hooks = hooks_for(&self.map, tag);

        for form in forms {
            let collider = self.physics.colliders.insert(piece_collider(tag, pose, form, hooks));

            self.surfaces.insert(collider, form.surfaces.clone());
            self.pieces[at].push(collider);
        }

        self.index_piece(at);
    }

    fn clear_piece(&mut self, at: usize) {
        let physics = &mut self.physics;

        for collider in self.pieces[at].drain(..) {
            physics.colliders.remove(collider, &mut physics.islands, &mut physics.bodies, &mut physics.soft_bodies, true);
            self.surfaces.remove(&collider);
        }
    }

    pub(crate) fn piece(&self, placement: u32) -> &[ColliderHandle] {
        self.pieces.get(placement as usize).map_or(&[], Vec::as_slice)
    }

    /// Hides a map piece in some worlds, none to show it everywhere again.
    pub fn hide_piece(&mut self, placement: u32, worlds: Vec<i32>) {
        self.map.hide(placement, worlds);

        let Some(piece) = self.pieces.get(placement as usize) else { return };
        let colliders = &mut self.physics.colliders;
        let Some(tag) = piece.first().and_then(|&collider| Tag::unpack(colliders[collider].user_data)) else { return };
        let hooks = hooks_for(&self.map, tag);

        for &collider in piece {
            colliders[collider].set_active_hooks(hooks);
        }
    }

    /// Takes a map piece out of the world or puts it back, for a building a
    /// script removed everywhere.
    pub fn set_piece_enabled(&mut self, placement: u32, enabled: bool) {
        let at = placement as usize;

        for &collider in self.pieces.get(at).map_or(&[][..], Vec::as_slice) {
            self.physics.colliders[collider].set_enabled(enabled);
        }

        if enabled && at < self.pieces.len() {
            self.index_piece(at);
        }
    }

    /// Puts a body's colliders where queries find them at once, as Jolt did,
    /// rather than at the next step.
    pub(crate) fn index_body(&mut self, id: BodyId) {
        let physics = &mut self.physics;
        let Some(body) = physics.bodies.get(id.0) else { return };

        for &handle in body.colliders() {
            let collider = &mut physics.colliders[handle];

            collider.set_position(body.position() * collider.position_wrt_parent().copied().unwrap_or(Pose::IDENTITY));
        }

        index(&mut physics.broad_phase, &physics.integration_parameters, &physics.colliders, body.colliders());
    }

    fn index_piece(&mut self, at: usize) {
        let physics = &mut self.physics;

        index(&mut physics.broad_phase, &physics.integration_parameters, &physics.colliders, &self.pieces[at]);
    }

    /// Takes a body out at once for everything that asks, and out of Rapier
    /// with the bodies removed around the same time.
    pub fn remove_body(&mut self, id: BodyId) {
        let physics = &mut self.physics;
        let Some(body) = physics.bodies.get_mut(id.0).filter(|body| body.user_data != GONE) else { return };

        body.user_data = GONE;
        body.set_linvel(Vector::ZERO, false);
        body.set_angvel(Vector::ZERO, false);
        body.sleep();

        for &collider in body.colliders() {
            physics.colliders[collider].user_data = GONE;
            physics.colliders[collider].set_active_hooks(FILTERED);
            self.surfaces.remove(&collider);
        }

        self.awake.remove(&id.0);
        self.leaving.push(id.0);
    }

    fn let_go(&mut self) {
        if self.leaving.is_empty() {
            return;
        }

        self.waited += 1;

        if self.leaving.len() < LEAVING_BATCH && self.waited < LEAVING_STEPS {
            return;
        }

        let physics = &mut self.physics;

        for handle in self.leaving.drain(..) {
            physics.bodies.remove(handle, &mut physics.islands, &mut physics.colliders, &mut physics.impulse_joints, &mut physics.multibody_joints, &mut physics.soft_bodies, true);
        }

        self.waited = 0;
    }

    pub(crate) fn surface_of(&self, collider: ColliderHandle, subshape: u32) -> u8 {
        self.surfaces.get(&collider).map_or(0, |surfaces| surfaces.of(subshape))
    }

    /// Gives a body and its colliders a new tag, such as another world.
    pub fn set_tag(&mut self, id: BodyId, tag: Tag) {
        let physics = &mut self.physics;
        let Some(body) = physics.bodies.get_mut(id.0).filter(|body| body.user_data != GONE) else { return };
        let hooks = hooks_for(&self.map, tag);

        body.user_data = tag.pack();
        body.wake_up(true);

        for &collider in body.colliders() {
            physics.colliders[collider].user_data = tag.pack();
            physics.colliders[collider].set_active_hooks(hooks);
        }
    }

    pub fn step(&mut self, elapsed: f32) {
        self.let_go();

        let hooks = Hooks { map: &self.map };
        let collector = Collector::default();

        self.events.clear();
        self.physics.integration_parameters.dt = elapsed;
        self.physics.step_with_events(&hooks, &collector);
        self.release_pushed();
        self.follow_stillness();
        self.events.collisions = collector.collisions.into_inner().unwrap_or_default();
        self.events.crossings = collector.crossings.into_inner().unwrap_or_default();
        self.note_stops();
    }

    pub fn events(&self) -> &Events {
        &self.events
    }

    /// The dynamic bodies awake now, which the simulation moves.
    pub fn awake_bodies(&self) -> Vec<Side> {
        let bodies = &self.physics.bodies;
        let sides = self.physics.islands.active_bodies().filter_map(|handle| Some(Side { tag: Tag::unpack(bodies.get(handle)?.user_data)?, id: Some(BodyId(handle)) }));

        sides.collect()
    }

    /// Runs Jolt's sleep test on the awake dynamic bodies and restarts the sleep
    /// timer of each that moved too far.
    fn follow_stillness(&mut self) {
        let physics = &mut self.physics;

        for handle in physics.islands.active_bodies() {
            let Some(stillness) = self.stillness.get_mut(handle.into_raw_parts().0 as usize).and_then(Option::as_mut) else { continue };
            let Some(body) = physics.bodies.get(handle).filter(|body| body.is_dynamic()) else { continue };

            if !stillness.follow(body.center_of_mass(), *body.rotation()) {
                physics.bodies[handle].activation_mut().time_since_can_sleep = 0.0;
            }
        }
    }

    fn note_stops(&mut self) {
        let awake: HashSet<RigidBodyHandle> = self.physics.islands.active_bodies().collect();
        let bodies = &self.physics.bodies;
        let stopped = self.awake.difference(&awake).filter(|&&handle| bodies.get(handle).is_some_and(RigidBody::is_sleeping));
        let sides = stopped.filter_map(|&handle| Tag::unpack(bodies[handle].user_data).map(|tag| Side { tag, id: Some(BodyId(handle)) }));

        self.events.stops = sides.filter(|side| side.tag.kind == Kind::Object).collect();
        self.awake = awake;
    }
}

fn index(broad_phase: &mut BroadPhaseBvh, parameters: &IntegrationParameters, colliders: &ColliderSet, handles: &[ColliderHandle]) {
    for &handle in handles {
        broad_phase.set_aabb(parameters, handle, colliders[handle].compute_aabb());
    }
}

fn piece_collider(tag: Tag, pose: Pose, form: &Built, hooks: ActiveHooks) -> Collider {
    let builder = ColliderBuilder::new(form.shape.clone())
        .position(pose * form.local)
        .friction(MAP_FRICTION)
        .restitution(MAP_RESTITUTION)
        .collision_groups(Layer::Static.groups())
        .user_data(tag.pack());

    tuned(builder, hooks).build()
}

struct Hooks<'a> {
    map: &'a MapPieces,
}

impl Hooks<'_> {
    fn meet(&self, context: &PairFilterContext) -> bool {
        let tag = |collider: ColliderHandle| Tag::unpack(context.colliders[collider].user_data);

        match (tag(context.collider1), tag(context.collider2)) {
            (Some(first), Some(second)) => self.map.meet(first, second),
            _ => false,
        }
    }
}

impl PhysicsHooks for Hooks<'_> {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        self.meet(context).then_some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    fn filter_intersection_pair(&self, context: &PairFilterContext) -> bool {
        self.meet(context)
    }
}

#[derive(Default)]
struct Collector {
    collisions: Mutex<Vec<Collision>>,
    crossings: Mutex<Vec<Crossing>>,
}

impl EventHandler for Collector {
    fn handle_collision_event(&self, bodies: &RigidBodySet, colliders: &ColliderSet, event: CollisionEvent, pair: Option<&ContactPair>) {
        if event.sensor() {
            self.cross(colliders, event);
        } else if let (true, Some(pair)) = (event.started(), pair) {
            self.collide(bodies, colliders, pair);
        }
    }

    fn handle_contact_force_event(&self, _: Real, _: &RigidBodySet, _: &ColliderSet, _: &ContactPair, _: Real) {}

    fn handle_soft_body_tear_event(&self, _: &SoftBodySet, _: &SoftBodyTearEvent) {}
}

impl Collector {
    fn cross(&self, colliders: &ColliderSet, event: CollisionEvent) {
        let (Some(first), Some(second)) = (side_of(colliders, event.collider1()), side_of(colliders, event.collider2())) else { return };
        let (zone, body) = if first.tag.kind == Kind::Zone { (first, second) } else { (second, first) };

        self.crossings.lock().unwrap().push(Crossing { zone, body, entered: event.started() });
    }

    /// Reports a first touch both ways, with the speed the two closed at along
    /// the normal before the solver answered it.
    fn collide(&self, bodies: &RigidBodySet, colliders: &ColliderSet, pair: &ContactPair) {
        let (Some(first), Some(second)) = (side_of(colliders, pair.collider1), side_of(colliders, pair.collider2)) else { return };
        let Some((point, normal)) = first_contact(colliders, pair) else { return };
        let speed = (velocity_at(bodies, colliders, pair.collider1, point) - velocity_at(bodies, colliders, pair.collider2, point)).dot(normal);
        let mut collisions = self.collisions.lock().unwrap();

        collisions.push(Collision { body: first, other: second, point, speed });
        collisions.push(Collision { body: second, other: first, point, speed });
    }
}

fn velocity_at(bodies: &RigidBodySet, colliders: &ColliderSet, collider: ColliderHandle, point: Vector) -> Vector {
    colliders[collider].parent().and_then(|body| bodies.get(body)).map_or(Vector::ZERO, |body| body.velocity_at_point(point))
}

fn side_of(colliders: &ColliderSet, collider: ColliderHandle) -> Option<Side> {
    let collider = colliders.get(collider)?;

    Some(Side { tag: Tag::unpack(collider.user_data)?, id: collider.parent().map(BodyId) })
}

fn first_contact(colliders: &ColliderSet, pair: &ContactPair) -> Option<(Vector, Vector)> {
    let manifold = pair.manifolds().iter().find(|manifold| !manifold.points.is_empty())?;
    let point = colliders.get(pair.collider1)?.position().transform_point(manifold.points[0].local_p1);

    Some((point, manifold.data.normal))
}
