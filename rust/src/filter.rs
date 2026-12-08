pub const COLLIDE_MAP: u8 = 1;
pub const COLLIDE_OBJECTS: u8 = 2;
pub const COLLIDE_STATIC: u8 = 4;
pub const COLLIDE_PLAYERS: u8 = 8;
pub const COLLIDE_VEHICLES: u8 = 16;
pub const COLLIDE_ACTORS: u8 = 64;
pub const COLLIDE_ALL: u8 = 95;

/// The interior the game shows map pieces of in every interior, its area 13.
pub const EVERY_INTERIOR: i32 = 13;

/// Where most things are, world 0 and interior 0.
const PLAIN: Context = Context { world: Scope::Only(0), interior: Scope::Only(0) };

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    Map = 1,
    Object = 2,
    Static = 3,
    Player = 4,
    Zone = 5,
    Vehicle = 6,
    Actor = 7,
}

impl Kind {
    const ALL: [Kind; 7] = [Kind::Map, Kind::Object, Kind::Static, Kind::Player, Kind::Zone, Kind::Vehicle, Kind::Actor];

    /// The kind numbered as above, from 1.
    pub fn of(value: u8) -> Option<Kind> {
        Self::ALL.get((value as usize).checked_sub(1)?).copied()
    }

    pub(crate) fn bit(self) -> u8 {
        match self {
            Kind::Map => COLLIDE_MAP,
            Kind::Object => COLLIDE_OBJECTS,
            Kind::Static => COLLIDE_STATIC,
            Kind::Player => COLLIDE_PLAYERS,
            Kind::Vehicle => COLLIDE_VEHICLES,
            Kind::Actor => COLLIDE_ACTORS,
            Kind::Zone => COLLIDE_ALL,
        }
    }
}

/// A world or an interior, or every one of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    Every,
    Only(i32),
}

impl Scope {
    /// A script's number for it, any negative one standing for every one.
    pub fn of(value: i32) -> Scope {
        if value < 0 { Scope::Every } else { Scope::Only(value) }
    }

    pub fn value(self) -> i32 {
        match self {
            Scope::Every => -1,
            Scope::Only(value) => value,
        }
    }

    fn meets(self, other: Scope) -> bool {
        match (self, other) {
            (Scope::Only(one), Scope::Only(another)) => one == another,
            _ => true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    pub world: Scope,
    pub interior: Scope,
}

impl Context {
    /// A context from a script's world and interior numbers.
    pub fn of(world: i32, interior: i32) -> Context {
        Context { world: Scope::of(world), interior: Scope::of(interior) }
    }

    pub(crate) fn matches(self, other: Context) -> bool {
        self.world.meets(other.world) && self.interior.meets(other.interior)
    }
}

/// What the filter knows of a collider, packed in its user data. A map piece
/// carries its placement as `index` and its interior in `context`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tag {
    pub kind: Kind,
    pub index: u32,
    pub collides: u8,
    pub context: Context,
}

impl Tag {
    pub fn pack(self) -> u128 {
        (self.index as u128)
            | (self.kind as u128) << 32
            | (self.collides as u128) << 40
            | (self.context.world.value() as u32 as u128) << 64
            | (self.context.interior.value() as u32 as u128) << 96
    }

    pub fn unpack(data: u128) -> Option<Tag> {
        Some(Tag {
            kind: Kind::of((data >> 32) as u8)?,
            index: data as u32,
            collides: (data >> 40) as u8,
            context: Context::of((data >> 64) as u32 as i32, (data >> 96) as u32 as i32),
        })
    }

    fn accepts(self, other: Tag) -> bool {
        self.kind == Kind::Zone || other.kind == Kind::Zone || self.collides & other.kind.bit() != 0
    }
}

/// How map pieces are seen: by their interior, or in every interior for a map
/// from ColAndreas, and not at all in the worlds a script removed them from.
#[derive(Default)]
pub struct MapPieces {
    colandreas: bool,
    hidden: Vec<Vec<i32>>,
}

impl MapPieces {
    pub fn new(colandreas: bool) -> MapPieces {
        MapPieces { colandreas, hidden: Vec::new() }
    }

    /// The worlds a placement is hidden in, none to show it everywhere again.
    pub fn hide(&mut self, placement: u32, worlds: Vec<i32>) {
        let at = placement as usize;

        if at >= self.hidden.len() {
            self.hidden.resize(at + 1, Vec::new());
        }

        self.hidden[at] = worlds;
    }

    pub fn meet(&self, first: Tag, second: Tag) -> bool {
        let placed = match (first.kind, second.kind) {
            (Kind::Map, Kind::Map) => false,
            (Kind::Map, _) => self.sees(first, second.context),
            (_, Kind::Map) => self.sees(second, first.context),
            _ => first.context.matches(second.context),
        };

        placed && first.accepts(second) && second.accepts(first)
    }

    /// Whether a collider meets every kind where most things are, so that it
    /// meets every other plain one and such a pair needs no filter.
    pub fn plain(&self, tag: Tag) -> bool {
        let placed = match tag.kind {
            Kind::Map => self.sees(tag, PLAIN),
            _ => PLAIN.matches(tag.context),
        };

        placed && tag.collides == COLLIDE_ALL
    }

    /// Whether a map piece is there for something in that context.
    pub fn sees(&self, piece: Tag, context: Context) -> bool {
        let interior = piece.context.interior;
        let inside = self.colandreas || interior.meets(context.interior) || interior == Scope::Only(EVERY_INTERIOR);

        inside && !self.hidden_in(piece.index, context.world)
    }

    fn hidden_in(&self, placement: u32, world: Scope) -> bool {
        let Scope::Only(world) = world else { return false };

        self.hidden.get(placement as usize).is_some_and(|worlds| worlds.contains(&world))
    }
}
