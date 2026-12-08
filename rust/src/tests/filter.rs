use crate::filter::{Context, Kind, MapPieces, Scope, Tag, COLLIDE_ALL, COLLIDE_OBJECTS, EVERY_INTERIOR};

fn body(kind: Kind, world: i32, interior: i32) -> Tag {
    Tag { kind, index: 1, collides: COLLIDE_ALL, context: Context::of(world, interior) }
}

fn piece(placement: u32, interior: i32) -> Tag {
    Tag { kind: Kind::Map, index: placement, collides: COLLIDE_ALL, context: Context::of(-1, interior) }
}

#[test]
fn bodies_meet_in_the_same_world_or_when_one_is_in_every_world() {
    let map = MapPieces::default();
    let three = body(Kind::Object, 3, 0);

    assert!(map.meet(three, body(Kind::Object, 3, 0)));
    assert!(map.meet(three, body(Kind::Object, -1, 0)));
    assert!(!map.meet(three, body(Kind::Object, 4, 0)));
}

#[test]
fn any_negative_world_a_script_gives_stands_for_every_world() {
    let map = MapPieces::default();

    assert!(map.meet(body(Kind::Object, -7, 0), body(Kind::Object, 3, 0)));
    assert_eq!(Context::of(-7, 2), Context { world: Scope::Every, interior: Scope::Only(2) });
    assert_eq!(Scope::of(-7).value(), -1);
    assert_eq!(Scope::of(9).value(), 9);
}

#[test]
fn bodies_meet_in_the_same_interior_or_when_one_is_in_every_interior() {
    let map = MapPieces::default();
    let five = body(Kind::Object, 0, 5);

    assert!(map.meet(five, body(Kind::Static, 0, 5)));
    assert!(map.meet(five, body(Kind::Static, 0, -1)));
    assert!(!map.meet(five, body(Kind::Static, 0, 6)));
}

#[test]
fn a_body_that_ignores_a_kind_is_ignored_by_it_too() {
    let map = MapPieces::default();
    let blind = Tag { collides: COLLIDE_ALL & !COLLIDE_OBJECTS, ..body(Kind::Static, 0, 0) };

    assert!(!map.meet(blind, body(Kind::Object, 0, 0)));
    assert!(!map.meet(body(Kind::Object, 0, 0), blind));
    assert!(map.meet(blind, body(Kind::Player, 0, 0)));
}

#[test]
fn a_zone_meets_every_kind_whatever_it_collides_with() {
    let map = MapPieces::default();
    let zone = Tag { collides: 0, ..body(Kind::Zone, 0, 0) };
    let blind = Tag { collides: 0, ..body(Kind::Object, 0, 0) };

    assert!(map.meet(zone, blind));
    assert!(map.meet(blind, zone));
}

#[test]
fn a_map_piece_meets_its_interior_every_interior_and_bodies_of_any_interior() {
    let map = MapPieces::default();

    assert!(map.meet(piece(0, 5), body(Kind::Object, 0, 5)));
    assert!(map.meet(piece(0, 5), body(Kind::Object, 0, -1)));
    assert!(!map.meet(piece(0, 5), body(Kind::Object, 0, 6)));
    assert!(map.meet(piece(0, EVERY_INTERIOR), body(Kind::Object, 0, 6)));
    assert!(map.meet(body(Kind::Object, 0, 5), piece(0, 5)));
}

#[test]
fn a_colandreas_map_ignores_interiors() {
    let map = MapPieces::new(true);

    assert!(map.meet(piece(0, 5), body(Kind::Object, 0, 6)));
}

#[test]
fn a_hidden_map_piece_is_gone_only_in_the_worlds_it_is_hidden_in() {
    let mut map = MapPieces::default();
    let hidden = piece(7, 0);

    map.hide(7, vec![2, 9]);

    assert!(!map.meet(hidden, body(Kind::Object, 2, 0)));
    assert!(!map.meet(hidden, body(Kind::Object, 9, 0)));
    assert!(map.meet(hidden, body(Kind::Object, 1, 0)));
    assert!(map.meet(hidden, body(Kind::Object, -1, 0)));
}

#[test]
fn a_map_piece_shown_again_is_back_in_every_world() {
    let mut map = MapPieces::default();
    let hidden = piece(7, 0);

    map.hide(7, vec![2]);
    map.hide(7, Vec::new());

    assert!(map.meet(hidden, body(Kind::Object, 2, 0)));
}

#[test]
fn map_pieces_never_meet_each_other() {
    assert!(!MapPieces::default().meet(piece(0, 0), piece(1, 0)));
}

#[test]
fn a_tag_comes_back_whole_from_its_packed_form() {
    let tag = Tag { kind: Kind::Vehicle, index: 0xFFFF_FFFE, collides: 0x5F, context: Context::of(2_000_000_000, -1) };

    assert_eq!(Tag::unpack(tag.pack()), Some(tag));
    assert_eq!(Tag::unpack(0), None);
}

#[test]
fn every_kind_keeps_its_number_and_collide_bit() {
    let kinds = [(Kind::Map, 1), (Kind::Object, 2), (Kind::Static, 4), (Kind::Player, 8), (Kind::Zone, COLLIDE_ALL), (Kind::Vehicle, 16), (Kind::Actor, 64)];

    for (kind, bit) in kinds {
        assert_eq!(Kind::of(kind as u8), Some(kind));
        assert_eq!(kind.bit(), bit);
    }

    assert_eq!(Kind::of(8), None);
    assert_eq!(Kind::of(0), None);
}

/// Pairs of plain colliders skip the filter, so any two must meet.
#[test]
fn plain_colliders_always_meet_each_other() {
    let mut map = MapPieces::new(false);
    let scopes = [-1, 0, 3, 5, EVERY_INTERIOR];
    let mut tags = Vec::new();

    map.hide(1, vec![0]);
    map.hide(2, vec![3]);

    for world in scopes {
        for interior in scopes {
            for collides in [COLLIDE_ALL, COLLIDE_ALL & !COLLIDE_OBJECTS] {
                let kinds = [Kind::Object, Kind::Static, Kind::Player, Kind::Zone, Kind::Vehicle, Kind::Actor];

                tags.extend(kinds.map(|kind| Tag { kind, index: 1, collides, context: Context::of(world, interior) }));
                tags.extend((0..3).map(|placement| Tag { collides, ..piece(placement, interior) }));
            }
        }
    }

    let plain: Vec<Tag> = tags.into_iter().filter(|&tag| map.plain(tag)).collect();

    for &first in &plain {
        for &second in plain.iter().filter(|second| first.kind != Kind::Map || second.kind != Kind::Map) {
            assert!(map.meet(first, second), "{first:?} and {second:?}");
        }
    }
}

#[test]
fn what_meets_every_kind_in_world_and_interior_0_is_plain() {
    let mut map = MapPieces::new(false);

    map.hide(1, vec![0]);

    assert!(map.plain(body(Kind::Object, 0, 0)));
    assert!(map.plain(body(Kind::Player, -1, -1)));
    assert!(map.plain(piece(0, 0)));
    assert!(map.plain(piece(0, EVERY_INTERIOR)));
    assert!(!map.plain(piece(0, 5)));
    assert!(!map.plain(piece(1, 0)));
    assert!(!map.plain(body(Kind::Object, 3, 0)));
    assert!(!map.plain(Tag { collides: COLLIDE_ALL & !COLLIDE_OBJECTS, ..body(Kind::Object, 0, 0) }));
}
