use super::{engine, floor, near};
use crate::abi::bodies::*;
use crate::abi::queries::*;
use crate::abi::shapes::*;
use crate::abi::step::SideRecord;
use crate::abi::*;
use crate::filter::{Kind, COLLIDE_ALL, COLLIDE_MAP};

fn block(engine: &mut Engine, index: u32, position: [f32; 3], world: i32) -> BodyRef {
    let shape = a3d_rust_box_shape(engine, &[1.0, 1.0, 1.0], &[0.0; 3], 12);
    let fields = BodyFields {
        tag: TagFields { kind: Kind::Static as u8, index, collides: COLLIDE_ALL, world, interior: 0 },
        motion: 0,
        layer: 0,
        sensor: false,
        position,
        rotation: [0.0, 0.0, 0.0, 1.0],
        shape,
        mass: 0.0,
        friction: 0.5,
        restitution: 1.0,
        linear_damping: 0.0,
        angular_damping: 0.0,
        gravity_scale: 1.0,
        ccd: false,
        can_sleep: true,
        rotates: true,
    };

    a3d_rust_add_body(engine, &fields)
}

fn everywhere() -> ReachFields {
    ReachFields { flags: COLLIDE_ALL, world: -1, interior: -1, ignore: [BodyRef::NONE; 2] }
}

fn cast(engine: &Engine, from: [f32; 3], to: [f32; 3], reach: &ReachFields) -> Option<HitRecord> {
    let mut hit = HitRecord::default();

    a3d_rust_cast_ray(engine, &from, &to, reach, &mut hit).then_some(hit)
}

#[test]
fn a_ray_reports_the_map_piece_it_meets_with_its_placement_surface_and_a_normal_facing_it() {
    let mut engine = engine();

    floor(&mut engine, 6, 0);

    let hit = cast(&engine, [0.5, 0.5, 5.0], [0.5, 0.5, -5.0], &everywhere()).unwrap();

    assert_eq!(hit.side, SideRecord { body: BodyRef::NONE, kind: Kind::Map as u8, index: 6 });
    assert!(near(hit.point[2], 0.0) && hit.normal == [0.0, 0.0, 1.0]);
    assert_eq!(hit.surface, 4);
    assert!(near(hit.fraction, 0.5));
    assert!(!hit.back);
    assert_eq!(cast(&engine, [9.0, 9.0, 5.0], [9.0, 9.0, -5.0], &everywhere()), None);
}

#[test]
fn a_ray_passes_other_worlds_left_out_kinds_and_ignored_bodies() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let near_one = block(&mut engine, 1, [0.5, 0.5, 3.0], 0);

    block(&mut engine, 2, [0.5, 0.5, 2.0], 4);

    let world = ReachFields { world: 0, ..everywhere() };
    let map = ReachFields { flags: COLLIDE_MAP, ..everywhere() };
    let ignoring = ReachFields { ignore: [BodyRef::NONE, near_one], ..world };
    let kind = |reach: &ReachFields| cast(&engine, [0.5, 0.5, 9.0], [0.5, 0.5, -9.0], reach).map(|hit| (hit.side.kind, hit.side.index));

    assert_eq!(kind(&world), Some((Kind::Static as u8, 1)));
    assert_eq!(kind(&map), Some((Kind::Map as u8, 0)));
    assert_eq!(kind(&ignoring), Some((Kind::Map as u8, 0)));
    assert_eq!(cast(&engine, [0.5, 0.5, 9.0], [0.5, 0.5, -9.0], &world).unwrap().side.body, near_one);
}

#[test]
fn a_ray_through_everything_fills_as_many_hits_as_it_has_room_for_nearest_first() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);
    block(&mut engine, 1, [0.5, 0.5, 3.0], 0);
    block(&mut engine, 2, [0.5, 0.5, 6.0], 0);

    let mut hits = [HitRecord::default(); 4];
    let found = unsafe { a3d_rust_cast_ray_all(&engine, &[0.5, 0.5, 9.0], &[0.5, 0.5, -9.0], &everywhere(), hits.as_mut_ptr(), 4) };
    let few = unsafe { a3d_rust_cast_ray_all(&engine, &[0.5, 0.5, 9.0], &[0.5, 0.5, -9.0], &everywhere(), hits.as_mut_ptr(), 2) };

    assert_eq!(found, 3);
    assert_eq!(few, 2);
    assert_eq!(hits.iter().take(3).map(|hit| hit.side.index).collect::<Vec<_>>(), vec![2, 1, 0]);
    assert_eq!(unsafe { a3d_rust_cast_ray_all(&engine, &[0.5, 0.5, 9.0], &[0.5, 0.5, -9.0], &everywhere(), std::ptr::null_mut(), 0) }, 0);
}

#[test]
fn a_swept_sphere_stops_where_it_touches() {
    let mut engine = engine();

    block(&mut engine, 1, [10.0, 0.0, 3.0], 0);

    let mut hit = HitRecord::default();

    assert!(a3d_rust_sweep_sphere(&engine, 0.5, &[0.0, 0.0, 3.0], &[20.0, 0.0, 3.0], &everywhere(), &mut hit));
    assert!(near(hit.point[0], 9.5) && near(hit.fraction * 20.0, 9.0));
    assert_eq!((hit.side.index, hit.surface), (1, 12));
    assert!(!a3d_rust_sweep_sphere(&engine, 0.5, &[0.0, 0.0, 3.0], &[0.0, 0.0, 30.0], &everywhere(), &mut hit));
}

#[test]
fn an_overlap_counts_everything_inside_and_fills_what_it_has_room_for() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    let inside = block(&mut engine, 1, [0.5, 0.5, 0.5], 0);

    block(&mut engine, 2, [30.0, 0.0, 0.5], 0);

    let ball = a3d_rust_sphere_shape(&mut engine, 2.0, &[0.0; 3], 0);
    let mut found = [SideRecord { body: BodyRef::NONE, kind: 0, index: 0 }; 4];
    let count = unsafe { a3d_rust_overlap_shape(&engine, ball, &[0.0; 3], &[0.0, 0.0, 0.0, 1.0], &everywhere(), found.as_mut_ptr(), 4) };
    let touching = unsafe { a3d_rust_overlap_shape(&engine, ball, &[0.0; 3], &[0.0, 0.0, 0.0, 1.0], &everywhere(), std::ptr::null_mut(), 0) };
    let mut sides: Vec<(u8, u32, BodyRef)> = found.iter().take(2).map(|side| (side.kind, side.index, side.body)).collect();

    sides.sort_by_key(|&(kind, index, _)| (kind, index));

    assert_eq!((count, touching), (2, 2));
    assert_eq!(sides, vec![(Kind::Map as u8, 0, BodyRef::NONE), (Kind::Static as u8, 1, inside)]);
    assert_eq!(unsafe { a3d_rust_overlap_shape(&engine, ShapeRef::NONE, &[0.0; 3], &[0.0, 0.0, 0.0, 1.0], &everywhere(), std::ptr::null_mut(), 0) }, 0);
}

#[test]
fn a_point_inside_a_solid_part_of_the_map_is_in_the_map() {
    let mut engine = engine();

    floor(&mut engine, 0, 0);

    assert!(a3d_rust_in_solid_map(&engine, &[0.5, 0.5, -1.0], &everywhere()));
    assert!(!a3d_rust_in_solid_map(&engine, &[0.5, 0.5, 1.0], &everywhere()));
    assert!(!a3d_rust_in_solid_map(&engine, &[0.5, 0.5, -1.0], &ReachFields { interior: 3, ..everywhere() }));
}
