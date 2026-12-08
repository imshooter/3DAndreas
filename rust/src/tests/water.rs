use crate::tests::{cuboid, dynamic, sphere};
use crate::filter::{Context, Kind, Tag, COLLIDE_ALL};
use crate::shapes::{self, Axis, Built, ModelParts};
use crate::water::Water;
use crate::world::{BodyId, BodySpec, Core, Settings};
use crate::math::{Pose, Vector};
use std::f32::consts::PI;

const STEP: f32 = 1.0 / 60.0;

fn floating(core: &mut Core, at: Vector, forms: Vec<Built>) -> BodyId {
    let tag = Tag { kind: Kind::Object, index: 1, collides: COLLIDE_ALL, context: Context::of(0, 0) };

    core.add_body(BodySpec { mass: 4.0, ..dynamic(tag, Pose::from_translation(at), forms) })
}

fn water(buoyancy: f32) -> Water {
    Water { level: 0.0, buoyancy, linear_drag: 0.5, angular_drag: 0.01 }
}

fn float_for(core: &mut Core, handle: BodyId, water: &Water, seconds: f32) {
    for _ in 0..(seconds / STEP).round() as usize {
        core.float(handle, water, STEP);
        core.step(STEP);
    }
}

#[test]
fn a_cube_half_under_has_half_its_volume_under_centred_a_quarter_down() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(300.0, -2000.0, 0.0), vec![cuboid(Vector::splat(0.5), 0)]);
    let immersion = core.immersion(handle, 0.0).unwrap();

    assert!((immersion.total - 1.0).abs() < 1e-4);
    assert!((immersion.submerged - 0.5).abs() < 1e-4);
    assert!((immersion.centre - Vector::new(0.0, 0.0, -0.25)).length() < 1e-4);
}

#[test]
fn a_body_above_the_water_is_not_under_it_and_does_not_float() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(0.0, 0.0, 3.0), vec![cuboid(Vector::splat(0.5), 0)]);

    assert!(core.immersion(handle, 0.0).is_none());
    assert!(!core.float(handle, &water(2.0), STEP));
}

#[test]
fn every_round_or_hull_shape_measures_near_its_true_volume() {
    let mut core = Core::new(Settings::default());
    let hull = ModelParts { boxes: vec![(Vector::splat(-0.5), Vector::splat(0.5), 0)], spheres: vec![(Vector::new(0.0, 0.0, 1.0), 0.5, 0)], ..ModelParts::default() };
    let cases = [
        (sphere(1.0, 0), 4.0 / 3.0 * PI),
        (shapes::cylinder(1.0, 1.0, Axis::Z, Vector::ZERO, 0), 2.0 * PI),
        (shapes::upright_capsule(1.0, 1.0, 0), 2.0 * PI + 4.0 / 3.0 * PI),
        (shapes::dynamic_model(&hull).unwrap(), 1.5),
    ];

    for (index, (form, expected)) in cases.into_iter().enumerate() {
        let handle = floating(&mut core, Vector::new(index as f32 * 10.0, 0.0, -20.0), vec![form]);
        let immersion = core.immersion(handle, 0.0).unwrap();

        assert!((immersion.total / expected - 1.0).abs() < 0.08, "shape {index} measured {}", immersion.total);
        assert!((immersion.submerged - immersion.total).abs() < 1e-3);
    }
}

#[test]
fn a_compound_measures_each_of_its_parts() {
    let mut core = Core::new(Settings::default());
    let two = ModelParts { boxes: vec![(Vector::new(-1.0, -0.5, -0.5), Vector::new(0.0, 0.5, 0.5), 0), (Vector::new(1.0, -0.5, -0.5), Vector::new(2.0, 0.5, 0.5), 0)], ..ModelParts::default() };
    let handle = floating(&mut core, Vector::ZERO, shapes::static_model(&two));
    let immersion = core.immersion(handle, 0.0).unwrap();

    assert!((immersion.total - 2.0).abs() < 1e-4);
    assert!((immersion.submerged - 1.0).abs() < 1e-4);
}

#[test]
fn a_body_twice_as_light_as_the_water_bobs_half_under() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(0.0, 0.0, 1.0), vec![cuboid(Vector::splat(0.5), 0)]);
    let steps = (10.0 / STEP).round() as usize;
    let mut heights = 0.0;

    float_for(&mut core, handle, &water(2.0), 10.0);

    for _ in 0..steps {
        float_for(&mut core, handle, &water(2.0), STEP);
        heights += core.pose(handle).unwrap().translation.z;
    }

    assert!((heights / steps as f32).abs() < 0.02, "bobs around {}", heights / steps as f32);
}

#[test]
fn a_body_as_heavy_as_the_water_stays_where_it_is_under() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(0.0, 0.0, -3.0), vec![cuboid(Vector::splat(0.5), 0)]);

    float_for(&mut core, handle, &water(1.0), 2.0);

    assert!((core.pose(handle).unwrap().translation.z + 3.0).abs() < 1e-3);
}

#[test]
fn the_water_slows_a_body_moving_and_turning_in_it() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(0.0, 0.0, -3.0), vec![cuboid(Vector::splat(0.5), 0)]);

    core.set_linear_velocity(handle, Vector::new(5.0, 0.0, 0.0), true);
    core.set_angular_velocity(handle, Vector::new(0.0, 0.0, 5.0), true);
    float_for(&mut core, handle, &water(1.0), 2.0);

    let velocity = core.velocity(handle).unwrap();

    assert!(velocity.linear.x < 2.5);
    assert!(velocity.angular.z < 4.9);
}


#[test]
fn a_body_slowed_by_the_water_each_step_comes_to_rest_and_sleeps() {
    let mut core = Core::new(Settings::default());
    let handle = floating(&mut core, Vector::new(0.0, 0.0, 1.0), vec![cuboid(Vector::splat(0.5), 0)]);
    let keep = 1.0 - STEP;

    for _ in 0..(20.0 / STEP) as usize {
        if core.is_awake(handle) && core.float(handle, &water(2.0), STEP) {
            let velocity = core.velocity(handle).unwrap();

            core.set_linear_velocity(handle, velocity.linear * keep, false);
            core.set_angular_velocity(handle, velocity.angular * keep, false);
        }

        core.step(STEP);
    }

    assert!(!core.is_awake(handle));
    assert!(core.pose(handle).unwrap().translation.z.abs() < 0.05);
}
