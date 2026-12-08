use crate::tests::{cuboid, everywhere, fixed, sensor, sphere};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL, COLLIDE_MAP, COLLIDE_OBJECTS};
use crate::queries::Reach;
use crate::shapes::{self, Axis, ModelParts};
use crate::world::{BodyId, Core, Settings};
use crate::math::{Pose, Vector};

fn tag(kind: Kind, index: u32, world: i32) -> Tag {
    Tag { kind, index, collides: COLLIDE_ALL, context: Context::of(world, 0) }
}

fn floor(core: &mut Core, placement: u32, interior: i32) {
    let square = ModelParts {
        vertices: vec![Vector::new(-50.0, -50.0, 0.0), Vector::new(50.0, -50.0, 0.0), Vector::new(50.0, 50.0, 0.0), Vector::new(-50.0, 50.0, 0.0)],
        triangles: vec![[0, 1, 2], [0, 2, 3]],
        triangle_surfaces: vec![30, 31],
        ..ModelParts::default()
    };
    let piece = Tag { kind: Kind::Map, index: placement, collides: COLLIDE_ALL, context: Context::of(-1, interior) };

    core.add_piece(piece, Pose::IDENTITY, &shapes::static_model(&square));
}

fn block(core: &mut Core, kind: Kind, index: u32, at: Vector, world: i32) -> BodyId {
    core.add_body(fixed(tag(kind, index, world), Pose::from_translation(at), vec![cuboid(Vector::splat(1.0), 12)]))
}

fn settled() -> Core {
    let mut core = Core::new(Settings::default());

    floor(&mut core, 0, 0);
    core
}

fn ready(mut core: Core) -> Core {
    core.step(1.0 / 60.0);
    core
}

#[test]
fn a_ray_reports_the_triangle_it_hits_with_its_surface_and_a_normal_facing_it() {
    let core = ready(settled());
    let hit = core.cast_ray(Vector::new(10.0, -20.0, 5.0), Vector::new(10.0, -20.0, -5.0), &everywhere()).unwrap();

    assert_eq!(hit.tag.kind, Kind::Map);
    assert!((hit.point.z).abs() < 1e-4);
    assert_eq!(hit.normal, Vector::Z);
    assert_eq!(hit.surface, 30);
    assert!((hit.fraction - 0.5).abs() < 1e-4);
}

#[test]
fn a_ray_from_below_meets_the_back_of_a_triangle() {
    let core = ready(settled());
    let hit = core.cast_ray(Vector::new(-10.0, 20.0, -5.0), Vector::new(-10.0, 20.0, 5.0), &everywhere()).unwrap();

    assert_eq!(hit.normal, -Vector::Z);
    assert_eq!(hit.surface, 31);
}

#[test]
fn a_ray_passes_kinds_left_out_of_its_flags() {
    let mut core = settled();

    block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);

    let core = ready(core);
    let objects = Reach { flags: COLLIDE_OBJECTS, ..everywhere() };
    let map = Reach { flags: COLLIDE_MAP, ..everywhere() };

    assert_eq!(core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &objects).unwrap().tag.kind, Kind::Object);
    assert_eq!(core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &map).unwrap().tag.kind, Kind::Map);
}

#[test]
fn a_ray_of_a_world_passes_bodies_of_other_worlds_and_pieces_hidden_there() {
    let mut core = settled();

    block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 4);
    core.hide_piece(0, vec![5]);

    let core = ready(core);
    let down = |world: i32| core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &Reach { context: Context::of(world, -1), ..everywhere() }).map(|hit| hit.tag.kind);

    assert_eq!(down(4), Some(Kind::Object));
    assert_eq!(down(3), Some(Kind::Map));
    assert_eq!(down(5), None);
    assert_eq!(down(-1), Some(Kind::Object));
}

#[test]
fn a_ray_of_an_interior_passes_map_pieces_of_other_interiors() {
    let mut core = Core::new(Settings::default());

    floor(&mut core, 0, 3);

    let core = ready(core);
    let down = |interior: i32| core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &Reach { context: Context::of(-1, interior), ..everywhere() }).is_some();

    assert!(down(3));
    assert!(down(-1));
    assert!(!down(4));
}

#[test]
fn a_ray_starting_inside_a_box_goes_on_to_what_lies_beyond() {
    let mut core = settled();

    block(&mut core, Kind::Static, 1, Vector::new(0.0, 0.0, 3.0), 0);

    let core = ready(core);
    let hit = core.cast_ray(Vector::new(0.0, 0.0, 3.0), Vector::new(0.0, 0.0, -10.0), &everywhere()).unwrap();

    assert_eq!(hit.tag.kind, Kind::Map);
}

#[test]
fn a_ray_passes_the_bodies_it_is_told_to_ignore_and_zones() {
    let mut core = settled();
    let ignored = block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);

    core.add_body(sensor(tag(Kind::Zone, 2, 0), Pose::from_translation(Vector::new(0.0, 0.0, 6.0)), vec![cuboid(Vector::splat(1.0), 0)]));

    let core = ready(core);
    let hit = core.cast_ray(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &Reach { ignore: [Some(ignored), None], ..everywhere() }).unwrap();

    assert_eq!(hit.tag.kind, Kind::Map);
}

#[test]
fn a_ray_through_everything_lists_each_body_nearest_first() {
    let mut core = settled();

    block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);
    block(&mut core, Kind::Static, 2, Vector::new(0.0, 0.0, 7.0), 0);

    let core = ready(core);
    let hits = core.cast_ray_all(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &everywhere(), 8);
    let order: Vec<(Kind, u32)> = hits.iter().map(|hit| (hit.tag.kind, hit.tag.index)).collect();

    assert_eq!(order, vec![(Kind::Static, 2), (Kind::Object, 1), (Kind::Map, 0)]);
    assert_eq!(core.cast_ray_all(Vector::new(0.0, 0.0, 10.0), Vector::new(0.0, 0.0, -10.0), &everywhere(), 2).len(), 2);
}

#[test]
fn a_swept_sphere_stops_where_it_touches() {
    let mut core = settled();

    block(&mut core, Kind::Static, 1, Vector::new(10.0, 0.0, 3.0), 0);

    let core = ready(core);
    let hit = core.sweep_sphere(0.5, Vector::new(0.0, 0.0, 3.0), Vector::new(20.0, 0.0, 3.0), &everywhere()).unwrap();

    assert_eq!(hit.tag.index, 1);
    assert!((hit.fraction * 20.0 - 8.5).abs() < 1e-3, "touched after {}", hit.fraction * 20.0);
    assert!((hit.point.x - 9.0).abs() < 1e-3);
    assert!((hit.normal - Vector::new(-1.0, 0.0, 0.0)).length() < 1e-3, "normal {:?}", hit.normal);
}

#[test]
fn an_overlap_lists_each_body_inside_once() {
    let mut core = settled();

    let inside = block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 1.0), 0);

    block(&mut core, Kind::Object, 2, Vector::new(1.5, 0.0, 1.0), 4);
    block(&mut core, Kind::Object, 3, Vector::new(30.0, 0.0, 1.0), 0);

    let core = ready(core);
    let found = core.overlap(&[sphere(2.0, 0)], Pose::from_translation(Vector::new(0.0, 0.0, 1.0)), &Reach { context: Context::of(0, -1), ..everywhere() });
    let mut sides: Vec<(Kind, u32, Option<BodyId>)> = found.iter().map(|side| (side.tag.kind, side.tag.index, side.id)).collect();

    sides.sort_by_key(|&(kind, index, _)| (kind as u8, index));

    assert_eq!(sides, vec![(Kind::Map, 0, None), (Kind::Object, 1, Some(inside))]);
}

#[test]
fn a_ray_tells_whether_it_met_a_triangle_from_behind() {
    let core = ready(settled());
    let above = core.cast_ray(Vector::new(0.0, 0.0, 5.0), Vector::new(0.0, 0.0, -5.0), &everywhere()).unwrap();
    let below = core.cast_ray(Vector::new(0.0, 0.0, -5.0), Vector::new(0.0, 0.0, 5.0), &everywhere()).unwrap();

    assert!(!above.back);
    assert!(below.back);
}

#[test]
fn a_point_inside_a_spherical_or_box_part_of_the_map_is_in_solid_map() {
    let mut core = settled();
    let pillar = ModelParts { boxes: vec![(Vector::new(10.0, 10.0, 0.0), Vector::new(12.0, 12.0, 6.0), 2)], spheres: vec![(Vector::new(-10.0, 0.0, 2.0), 1.0, 3)], ..ModelParts::default() };
    let piece = Tag { kind: Kind::Map, index: 1, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

    core.add_piece(piece, Pose::IDENTITY, &shapes::static_model(&pillar));
    block(&mut core, Kind::Object, 1, Vector::new(0.0, 10.0, 1.0), 0);

    let core = ready(core);
    let everywhere = everywhere();

    assert!(core.in_solid_map(Vector::new(11.0, 11.0, 3.0), &everywhere));
    assert!(core.in_solid_map(Vector::new(-10.0, 0.0, 2.5), &everywhere));
    assert!(!core.in_solid_map(Vector::new(0.0, 0.0, -3.0), &everywhere));
    assert!(!core.in_solid_map(Vector::new(0.0, 10.0, 1.0), &everywhere));
}

fn walls(core: &mut Core) {
    let two = ModelParts {
        vertices: vec![
            Vector::new(2.0, -5.0, -5.0),
            Vector::new(2.0, 5.0, -5.0),
            Vector::new(2.0, 5.0, 5.0),
            Vector::new(2.0, -5.0, 5.0),
            Vector::new(4.0, -5.0, -5.0),
            Vector::new(4.0, 5.0, -5.0),
            Vector::new(4.0, 5.0, 5.0),
            Vector::new(4.0, -5.0, 5.0),
        ],
        triangles: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
        triangle_surfaces: vec![5, 5, 6, 6],
        ..ModelParts::default()
    };
    let piece = Tag { kind: Kind::Map, index: 7, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

    core.add_piece(piece, Pose::IDENTITY, &shapes::static_model(&two));
}

#[test]
fn a_ray_through_a_mesh_lists_every_triangle_it_crosses() {
    let mut core = Core::new(Settings::default());

    walls(&mut core);

    let core = ready(core);
    let hits = core.cast_ray_all(Vector::new(0.0, 1.0, -2.0), Vector::new(10.0, 1.0, -2.0), &everywhere(), 8);
    let crossed: Vec<(u8, i32)> = hits.iter().map(|hit| (hit.surface, hit.point.x.round() as i32)).collect();

    assert_eq!(crossed, vec![(5, 2), (6, 4)]);
}

#[test]
fn a_ray_along_the_edge_two_triangles_share_meets_the_surface_once() {
    let mut core = Core::new(Settings::default());

    walls(&mut core);

    let core = ready(core);
    let hits = core.cast_ray_all(Vector::new(0.0, 1.0, 1.0), Vector::new(10.0, 1.0, 1.0), &everywhere(), 8);

    assert_eq!(hits.len(), 2);
}

#[test]
fn a_ray_starting_inside_one_part_of_a_compound_meets_its_other_parts() {
    let mut core = Core::new(Settings::default());
    let pair = ModelParts { boxes: vec![(Vector::new(-1.0, -1.0, -1.0), Vector::new(1.0, 1.0, 1.0), 8), (Vector::new(4.0, -1.0, -1.0), Vector::new(6.0, 1.0, 1.0), 9)], ..ModelParts::default() };
    let piece = Tag { kind: Kind::Map, index: 3, collides: COLLIDE_ALL, context: Context::of(-1, 0) };

    core.add_piece(piece, Pose::IDENTITY, &shapes::static_model(&pair));

    let core = ready(core);
    let hit = core.cast_ray(Vector::ZERO, Vector::new(10.0, 0.0, 0.0), &everywhere()).unwrap();
    let all = core.cast_ray_all(Vector::ZERO, Vector::new(10.0, 0.0, 0.0), &everywhere(), 8);

    assert!((hit.point.x - 4.0).abs() < 1e-4);
    assert_eq!(hit.surface, 9);
    assert_eq!(hit.normal, -Vector::X);
    assert_eq!(all.len(), 1);
    assert_eq!(all[0].surface, 9);
}

#[test]
fn a_swept_sphere_reports_the_surface_of_the_triangle_it_touches() {
    let core = ready(settled());
    let down = |x: f32, y: f32| core.sweep_sphere(0.5, Vector::new(x, y, 5.0), Vector::new(x, y, -5.0), &everywhere()).unwrap().surface;

    assert_eq!(down(10.0, -20.0), 30);
    assert_eq!(down(-10.0, 20.0), 31);
}

#[test]
fn a_long_ray_meets_a_round_shape_where_it_is() {
    let mut core = Core::new(Settings::default());
    let forms = [sphere(1.0, 0), shapes::cylinder(2.0, 1.0, Axis::Z, Vector::ZERO, 0), shapes::upright_capsule(1.0, 1.0, 0)];

    for (index, form) in forms.into_iter().enumerate() {
        core.add_body(fixed(tag(Kind::Static, index as u32, 0), Pose::from_translation(Vector::new(1500.0, index as f32 * 10.0, 0.0)), vec![form]));
    }

    let core = ready(core);

    for index in 0..3 {
        let y = index as f32 * 10.0;
        let hit = core.cast_ray(Vector::new(-1500.0, y, 0.0), Vector::new(3000.0, y, 0.0), &everywhere()).unwrap();

        assert!((hit.point.x - 1499.0).abs() < 0.01, "shape {index} met at {}", hit.point.x);
    }
}

fn down_from(core: &Core, x: f32) -> Option<Kind> {
    core.cast_ray(Vector::new(x, 0.0, 10.0), Vector::new(x, 0.0, -10.0), &everywhere()).map(|hit| hit.tag.kind)
}

#[test]
fn a_map_piece_is_met_before_any_step() {
    let core = settled();

    assert_eq!(down_from(&core, 0.0), Some(Kind::Map));
}

#[test]
fn a_body_made_between_steps_is_met_at_once() {
    let mut core = ready(settled());

    block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);

    assert_eq!(down_from(&core, 0.0), Some(Kind::Object));
    assert_eq!(core.overlap(&[sphere(0.5, 0)], Pose::from_translation(Vector::new(0.0, 0.0, 3.0)), &Reach { flags: COLLIDE_OBJECTS, ..everywhere() }).len(), 1);
}

#[test]
fn a_body_moved_between_steps_is_met_where_it_now_is() {
    let mut core = settled();
    let moved = block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);
    let mut core = ready(core);

    core.set_pose(moved, Pose::from_translation(Vector::new(20.0, 0.0, 3.0)), false);

    assert_eq!(down_from(&core, 0.0), Some(Kind::Map));
    assert_eq!(down_from(&core, 20.0), Some(Kind::Object));
}

#[test]
fn a_removed_body_is_passed_at_once() {
    let mut core = settled();
    let removed = block(&mut core, Kind::Object, 1, Vector::new(0.0, 0.0, 3.0), 0);
    let mut core = ready(core);

    core.remove_body(removed);

    assert_eq!(down_from(&core, 0.0), Some(Kind::Map));
}

#[test]
fn a_map_piece_taken_out_is_passed_at_once_and_met_again_once_back() {
    let mut core = ready(settled());

    core.set_piece_enabled(0, false);

    assert_eq!(down_from(&core, 0.0), None);

    core.set_piece_enabled(0, true);

    assert_eq!(down_from(&core, 0.0), Some(Kind::Map));

    core.step(1.0 / 60.0);
    core.set_piece_enabled(0, false);
    core.step(1.0 / 60.0);
    core.set_piece_enabled(0, true);

    assert_eq!(down_from(&core, 0.0), Some(Kind::Map));
}

#[test]
fn an_overlap_lists_a_body_of_many_parts_once() {
    let mut core = settled();
    let tag = Tag { kind: Kind::Object, index: 4, collides: COLLIDE_ALL, context: Context::of(0, 0) };
    let parts = vec![shapes::described_box(Vector::splat(1.0), Vector::new(-0.5, 0.0, 3.0), 0), shapes::described_box(Vector::splat(1.0), Vector::new(0.5, 0.0, 3.0), 0)];
    let pair = core.add_body(fixed(tag, Pose::IDENTITY, parts));
    let found = core.overlap(&[sphere(2.0, 0)], Pose::from_translation(Vector::new(0.0, 0.0, 3.0)), &Reach { flags: COLLIDE_OBJECTS, ..everywhere() });

    assert_eq!(found.iter().map(|side| side.id).collect::<Vec<_>>(), vec![Some(pair)]);
}
