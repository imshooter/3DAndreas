use crate::math::{Rotation, Vector};

/// How far each test point may wander while a body waits to sleep: Jolt's
/// point velocity threshold of 0.03 times its time before sleep of 0.5.
const WANDER: f32 = 0.03 * 0.5;

#[derive(Clone, Copy)]
struct Sphere {
    centre: Vector,
    radius: f32,
}

impl Sphere {
    fn at(centre: Vector) -> Sphere {
        Sphere { centre, radius: 0.0 }
    }

    /// Grows just enough to take in a point, as Jolt's `EncapsulatePoint`.
    fn take_in(&mut self, point: Vector) -> f32 {
        let offset = point - self.centre;
        let distance = offset.length();

        if distance > self.radius {
            let radius = 0.5 * (self.radius + distance);

            self.centre += offset * ((radius - self.radius) / distance);
            self.radius = radius;
        }

        self.radius
    }
}

/// Jolt's sleep test: a body keeps still while its centre of mass and the ends
/// of the two longest axes of its bounds each stay inside a sphere of `WANDER`.
pub(crate) struct Stillness {
    ends: [Vector; 2],
    spheres: [Sphere; 3],
}

impl Stillness {
    pub(crate) fn new(half: Vector, centre: Vector, rotation: Rotation) -> Stillness {
        let ends = longest_axes(half);

        Stillness { ends, spheres: points(ends, centre, rotation).map(Sphere::at) }
    }

    /// Follows the body to where a step left it, and tells whether it is still
    /// within reach of where it began to keep still; when not, it begins again.
    pub(crate) fn follow(&mut self, centre: Vector, rotation: Rotation) -> bool {
        let points = points(self.ends, centre, rotation);
        let still = self.spheres.iter_mut().zip(points).all(|(sphere, point)| sphere.take_in(point) <= WANDER);

        if !still {
            self.spheres = points.map(Sphere::at);
        }

        still
    }
}

fn points(ends: [Vector; 2], centre: Vector, rotation: Rotation) -> [Vector; 3] {
    [centre, centre + rotation * ends[0], centre + rotation * ends[1]]
}

/// The two longest half axes, leaving out the one Jolt's
/// `GetLowestComponentIndex` names.
fn longest_axes(half: Vector) -> [Vector; 2] {
    let (x, y, z) = (Vector::X * half.x, Vector::Y * half.y, Vector::Z * half.z);

    if half.x < half.y {
        if half.z < half.x { [x, y] } else { [y, z] }
    } else if half.z < half.y {
        [x, y]
    } else {
        [x, z]
    }
}
