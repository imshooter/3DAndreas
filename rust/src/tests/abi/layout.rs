use crate::abi::bodies::*;
use crate::abi::queries::*;
use crate::abi::shapes::*;
use crate::abi::step::*;
use crate::abi::SettingsFields;
use crate::water::Water;
use std::mem::size_of;

/// The sizes `src/rust.hpp` asserts for the component's side, on MSVC, where
/// a 64-bit number is aligned to 8 bytes in 32 and in 64 bits alike.
#[test]
fn every_record_without_pointers_keeps_the_size_the_header_asserts() {
    let sizes = [
        ("settings", size_of::<SettingsFields>(), 12),
        ("sphere", size_of::<SphereFields>(), 20),
        ("box", size_of::<BoxFields>(), 28),
        ("measures", size_of::<Measures>(), 8),
        ("tag", size_of::<TagFields>(), 20),
        ("body", size_of::<BodyFields>(), 84),
        ("pose", size_of::<PoseRecord>(), 28),
        ("velocity", size_of::<VelocityRecord>(), 24),
        ("bounds", size_of::<BoundsRecord>(), 24),
        ("water", size_of::<Water>(), 16),
        ("side", size_of::<SideRecord>(), 16),
        ("collision", size_of::<CollisionRecord>(), 48),
        ("crossing", size_of::<CrossingRecord>(), 40),
        ("reach", size_of::<ReachFields>(), 32),
        ("hit", size_of::<HitRecord>(), 56),
        ("shape", size_of::<ShapeRef>(), 4),
        ("body ref", size_of::<BodyRef>(), 8),
    ];

    for (name, actual, asserted) in sizes {
        assert_eq!(actual, asserted, "{name}");
    }
}
