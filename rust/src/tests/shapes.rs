use crate::tests::{cuboid, everywhere, fixed, sphere};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};
use crate::shapes::{self, Axis, Built, ModelParts, Surfaces, MINIMUM_HALF_EXTENT};
use crate::world::{Core, Settings};
use crate::math::{Pose, Vector};

fn square(surface: u8) -> ModelParts {
    ModelParts {
        spheres: Vec::new(),
        boxes: Vec::new(),
        vertices: vec![Vector::new(0.0, 0.0, 0.0), Vector::new(4.0, 0.0, 0.0), Vector::new(4.0, 4.0, 0.0), Vector::new(0.0, 4.0, 0.0)],
        triangles: vec![[0, 1, 2], [0, 2, 3]],
        triangle_surfaces: vec![surface, surface + 1],
    }
}

fn placed(forms: Vec<Built>) -> Core {
    let mut core = Core::new(Settings::default());
    let tag = Tag { kind: Kind::Static, index: 0, collides: COLLIDE_ALL, context: Context::of(0, 0) };

    core.add_body(fixed(tag, Pose::IDENTITY, forms));
    core.step(1.0 / 60.0);
    core
}

/// Where a ray between two points first meets the shape, and its surface there.
fn met(core: &Core, from: Vector, to: Vector) -> Option<(Vector, u8)> {
    core.cast_ray(from, to, &everywhere()).map(|hit| (hit.point, hit.surface))
}

fn down(core: &Core, x: f32, y: f32) -> Option<(f32, u8)> {
    met(core, Vector::new(x, y, 10.0), Vector::new(x, y, -10.0)).map(|(point, surface)| (point.z, surface))
}

fn near(value: f32, expected: f32) -> bool {
    (value - expected).abs() < 1e-3
}

#[test]
fn a_sphere_or_box_never_shrinks_below_the_minimum_extent() {
    let ball = placed(vec![sphere(0.0, 3)]);
    let flat = placed(vec![cuboid(Vector::new(1.0, 1.0, 0.0), 3)]);

    assert_eq!(down(&ball, 0.0, 0.0).map(|(z, surface)| (near(z, MINIMUM_HALF_EXTENT), surface)), Some((true, 3)));
    assert!(near(down(&flat, 0.5, 0.5).unwrap().0, MINIMUM_HALF_EXTENT));
}

#[test]
fn a_cylinder_stands_on_the_axis_it_is_given() {
    for (axis, direction) in [(Axis::X, Vector::X), (Axis::Y, Vector::Y), (Axis::Z, Vector::Z)] {
        let core = placed(vec![shapes::cylinder(2.0, 0.5, axis, Vector::ZERO, 0)]);
        let end = met(&core, -direction * 10.0, direction * 10.0).unwrap().0.dot(direction);

        assert!(near(end, -2.0), "{axis:?} reached the cylinder at {end}");
    }
}

#[test]
fn a_described_shape_is_moved_by_its_offset() {
    let core = placed(vec![shapes::described_sphere(1.0, Vector::new(0.0, 0.0, 5.0), 0)]);

    assert!(near(met(&core, Vector::new(0.0, 0.0, -10.0), Vector::new(0.0, 0.0, 10.0)).unwrap().0.z, 4.0));
}

#[test]
fn a_map_model_keeps_the_surface_of_every_triangle_and_part() {
    let mut model = square(20);

    model.boxes.push((Vector::new(9.0, -1.0, -1.0), Vector::new(11.0, 1.0, 1.0), 7));
    model.spheres.push((Vector::new(20.0, 0.0, 0.0), 1.0, 9));

    let core = placed(shapes::static_model(&model));

    assert_eq!(down(&core, 3.0, 1.0).unwrap().1, 20);
    assert_eq!(down(&core, 1.0, 3.0).unwrap().1, 21);
    assert_eq!(down(&core, 10.0, 0.0).unwrap().1, 7);
    assert_eq!(down(&core, 20.0, 0.0).unwrap().1, 9);
}

#[test]
fn a_map_model_without_parts_or_triangles_builds_nothing() {
    let empty = ModelParts { spheres: vec![(Vector::ZERO, 0.0, 1)], ..ModelParts::default() };

    assert!(shapes::static_model(&empty).is_empty());
}

#[test]
fn a_lone_part_stays_itself_for_a_moving_model() {
    let model = ModelParts { boxes: vec![(Vector::new(-1.0, -2.0, -2.0), Vector::new(1.0, 2.0, 4.0), 4)], ..ModelParts::default() };
    let core = placed(vec![shapes::dynamic_model(&model).unwrap()]);

    assert_eq!(down(&core, 0.9, 1.9).map(|(z, surface)| (near(z, 4.0), surface)), Some((true, 4)));
    assert!(near(met(&core, Vector::new(0.0, 0.0, -10.0), Vector::ZERO).unwrap().0.z, -2.0));
    assert!(near(met(&core, Vector::new(10.0, 0.0, 0.0), Vector::ZERO).unwrap().0.x, 1.0));
}

#[test]
fn a_moving_model_is_the_hull_of_all_its_points() {
    let mut model = square(5);

    model.vertices.push(Vector::new(2.0, 2.0, 3.0));

    let core = placed(vec![shapes::dynamic_model(&model).unwrap()]);

    assert_eq!(down(&core, 2.0, 2.0).map(|(z, surface)| (near(z, 3.0), surface)), Some((true, 5)));
    assert!(near(down(&core, 0.5, 0.5).unwrap().0, 0.75));
}

#[test]
fn a_flat_moving_model_falls_back_to_its_bounding_box() {
    let core = placed(vec![shapes::dynamic_model(&square(5)).unwrap()]);

    assert!(near(down(&core, 2.0, 2.0).unwrap().0, MINIMUM_HALF_EXTENT));
    assert!(down(&core, 3.9, 3.9).is_some());
    assert!(down(&core, 4.1, 2.0).is_none());
}

#[test]
fn a_moving_model_of_too_few_points_has_no_shape() {
    let model = ModelParts { vertices: vec![Vector::ZERO, Vector::X], ..ModelParts::default() };

    assert!(shapes::dynamic_model(&model).is_none());
}

#[test]
fn surfaces_past_the_last_part_fall_back_to_the_first() {
    let each = Surfaces::Each(vec![3, 4].into());

    assert_eq!(each.of(1), 4);
    assert_eq!(each.of(9), 3);
}

#[test]
fn a_moving_model_of_two_boxes_is_the_hull_of_their_corners() {
    let model = ModelParts { boxes: vec![(Vector::new(0.0, 0.0, 0.0), Vector::new(1.0, 1.0, 1.0), 6), (Vector::new(3.0, 0.0, 2.0), Vector::new(4.0, 1.0, 3.0), 7)], ..ModelParts::default() };
    let core = placed(vec![shapes::dynamic_model(&model).unwrap()]);

    assert_eq!(down(&core, 2.0, 0.5).map(|(z, surface)| (near(z, 7.0 / 3.0), surface)), Some((true, 6)));
}

#[test]
fn a_shape_holds_the_volume_of_its_solid_parts_but_none_for_its_mesh() {
    let mut model = square(5);

    model.boxes.push((Vector::new(0.0, 0.0, 0.0), Vector::new(2.0, 1.0, 3.0), 4));

    assert!(near(shapes::volume(&shapes::static_model(&model)), 6.0));
    assert!(near(shapes::volume(&[sphere(1.0, 0)]), 4.0 / 3.0 * std::f32::consts::PI));
}

#[test]
fn a_shape_reaches_as_far_as_the_corner_of_the_box_around_it() {
    let offset = shapes::described_box(Vector::new(2.0, 4.0, 4.0), Vector::new(10.0, 0.0, 0.0), 0);

    assert!(near(shapes::reach(&[offset]), 3.0));
    assert!(near(shapes::reach(&[sphere(2.0, 0), cuboid(Vector::new(3.0, 0.5, 0.5), 0)]), (9.0f32 + 4.0 + 4.0).sqrt()));
}
