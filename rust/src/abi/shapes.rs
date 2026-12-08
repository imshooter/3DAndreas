use super::{slice, vector, Engine, Numbered};
use crate::math::Vector;
use crate::shapes::{self, Axis, Built, ModelParts};

/// A shape the component keeps a number for, `NONE` for no shape.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShapeRef(u32);

impl ShapeRef {
    pub const NONE: ShapeRef = ShapeRef(0);
}

/// The shapes the component holds numbers for, the numbers of forgotten
/// ones given out again.
#[derive(Default)]
pub struct Shapes {
    kept: Vec<Option<Vec<Built>>>,
    free: Vec<usize>,
}

impl Shapes {
    fn keep(&mut self, forms: Vec<Built>) -> ShapeRef {
        if forms.is_empty() {
            return ShapeRef::NONE;
        }

        let at = self.free.pop().unwrap_or(self.kept.len());

        if at == self.kept.len() {
            self.kept.push(None);
        }

        self.kept[at] = Some(forms);
        ShapeRef(at as u32 + 1)
    }

    pub(crate) fn get(&self, shape: ShapeRef) -> Option<&[Built]> {
        let at = (shape.0 as usize).checked_sub(1)?;

        self.kept.get(at)?.as_deref()
    }

    fn forget(&mut self, shape: ShapeRef) {
        if self.get(shape).is_some() {
            let at = shape.0 as usize - 1;

            self.kept[at] = None;
            self.free.push(at);
        }
    }
}

#[repr(C)]
pub struct SphereFields {
    pub centre: [f32; 3],
    pub radius: f32,
    pub surface: u8,
}

#[repr(C)]
pub struct BoxFields {
    pub low: [f32; 3],
    pub high: [f32; 3],
    pub surface: u8,
}

/// A model's collision as the database gives it; triangles carry one surface
/// each.
#[repr(C)]
pub struct ModelFields {
    pub spheres: *const SphereFields,
    pub sphere_count: u32,
    pub boxes: *const BoxFields,
    pub box_count: u32,
    pub vertices: *const [f32; 3],
    pub vertex_count: u32,
    pub triangles: *const [u32; 3],
    pub triangle_surfaces: *const u8,
    pub triangle_count: u32,
}

impl ModelFields {
    /// The parts, leaving out triangles that name corners the model lacks.
    unsafe fn parts(&self) -> ModelParts {
        let vertices: Vec<Vector> = unsafe { slice(self.vertices, self.vertex_count) }.iter().map(vector).collect();
        let triangles = unsafe { slice(self.triangles, self.triangle_count) };
        let surfaces = unsafe { slice(self.triangle_surfaces, self.triangle_count) };
        let kept: Vec<(&[u32; 3], &u8)> = triangles.iter().zip(surfaces).filter(|(corners, _)| corners.iter().all(|&corner| (corner as usize) < vertices.len())).collect();

        ModelParts {
            spheres: unsafe { slice(self.spheres, self.sphere_count) }.iter().map(|sphere| (vector(&sphere.centre), sphere.radius, sphere.surface)).collect(),
            boxes: unsafe { slice(self.boxes, self.box_count) }.iter().map(|part| (vector(&part.low), vector(&part.high), part.surface)).collect(),
            triangles: kept.iter().map(|&(corners, _)| *corners).collect(),
            triangle_surfaces: kept.iter().map(|&(_, &surface)| surface).collect(),
            vertices,
        }
    }
}

/// # Safety
/// The pointers in `model` hold as many values as their counts say.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_static_model_shape(engine: &mut Engine, model: &ModelFields) -> ShapeRef {
    engine.shapes.keep(shapes::static_model(&unsafe { model.parts() }))
}

/// # Safety
/// The pointers in `model` hold as many values as their counts say.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn a3d_rust_dynamic_model_shape(engine: &mut Engine, model: &ModelFields) -> ShapeRef {
    engine.shapes.keep(shapes::dynamic_model(&unsafe { model.parts() }).into_iter().collect())
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_sphere_shape(engine: &mut Engine, radius: f32, offset: &[f32; 3], surface: u8) -> ShapeRef {
    engine.shapes.keep(vec![shapes::described_sphere(radius, vector(offset), surface)])
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_box_shape(engine: &mut Engine, size: &[f32; 3], offset: &[f32; 3], surface: u8) -> ShapeRef {
    engine.shapes.keep(vec![shapes::described_box(vector(size), vector(offset), surface)])
}

/// A cylinder standing on axis 0 (X), 1 (Y) or 2 (Z).
#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_cylinder_shape(engine: &mut Engine, half_height: f32, radius: f32, axis: u8, offset: &[f32; 3], surface: u8) -> ShapeRef {
    let Some(axis) = Axis::numbered(axis) else { return ShapeRef::NONE };

    engine.shapes.keep(vec![shapes::cylinder(half_height, radius, axis, vector(offset), surface)])
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_capsule_shape(engine: &mut Engine, half_height: f32, radius: f32, surface: u8) -> ShapeRef {
    engine.shapes.keep(vec![shapes::upright_capsule(half_height, radius, surface)])
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_forget_shape(engine: &mut Engine, shape: ShapeRef) {
    engine.shapes.forget(shape);
}

/// How much room a shape's solid parts take and how far it reaches from its
/// centre, both zero for no shape.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measures {
    pub volume: f32,
    pub reach: f32,
}

#[unsafe(no_mangle)]
pub extern "C" fn a3d_rust_measure_shape(engine: &Engine, shape: ShapeRef) -> Measures {
    engine.shapes.get(shape).map_or_else(Measures::default, |forms| Measures { volume: shapes::volume(forms), reach: shapes::reach(forms) })
}
