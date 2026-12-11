//! Discs that roll on a table of walls and pockets, worked out from one event to the next: the
//! earliest knock, wall, wall end or pocket, or the tick where every rolling disc slows down.

/// How a table slows its discs: each tick a disc loses `rolling + damping * speed` times the tick,
/// and stops under `stop`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Rules {
    pub rolling: f32,
    pub damping: f32,
    pub stop: f32,
    pub tick: f32,
}

/// A two-sided wall from one end to the other; its ends bounce discs like a point.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Wall {
    pub from_x: f32,
    pub from_y: f32,
    pub to_x: f32,
    pub to_y: f32,
    pub bounce: f32,
    pub keep: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Pocket {
    pub x: f32,
    pub y: f32,
    pub radius: f32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Disc {
    pub x: f32,
    pub y: f32,
    pub radius: f32,
    pub bounce: f32,
    pub live: bool,
}

#[repr(i32)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Move = 0,
    Knock = 1,
    Wall = 2,
    Pocket = 3,
}

/// Where a disc was when something happened to it, and the index of its next step.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Step {
    pub disc: i32,
    pub kind: Kind,
    pub time: i32,
    pub x: f32,
    pub y: f32,
    pub next: i32,
    pub other: i32,
    pub speed: f32,
}

/// A table set for a run, the discs where they start.
pub struct Table<'a> {
    pub rules: Rules,
    pub walls: &'a [Wall],
    pub pockets: &'a [Pocket],
    pub discs: &'a mut [Disc],
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Hit {
    Tick,
    Knock,
    Wall,
    End,
    Pocket,
}

#[derive(Clone, Copy)]
struct Event {
    time: f32,
    hit: Hit,
    which: usize,
    other: usize,
    normal_x: f32,
    normal_y: f32,
}

/// When a disc at `(x, y)` from a point, moving at `(vx, vy)` towards it, comes within `radius`:
/// `0` when it already is, `-1` when it never does.
fn meet_time(x: f32, y: f32, vx: f32, vy: f32, radius: f32) -> f32 {
    let a = vx * vx + vy * vy;
    let b = x * vx + y * vy;
    if a == 0.0 || b >= 0.0 {
        return -1.0;
    }
    let c = x * x + y * y - radius * radius;
    if c <= 0.0 {
        return 0.0;
    }
    let d = b * b - a * c;
    if d < 0.0 {
        return -1.0;
    }
    (-b - d.sqrt()) / a
}

struct Run<'s> {
    vx: Vec<f32>,
    vy: Vec<f32>,
    last: Vec<i32>,
    steps: &'s mut [Step],
    count: usize,
    limit: usize,
}

impl Run<'_> {
    fn moving(&self, disc: usize) -> bool {
        self.vx[disc] != 0.0 || self.vy[disc] != 0.0
    }

    fn add(&mut self, discs: &[Disc], which: usize, kind: Kind, time: f32, other: i32, speed: f32) {
        if self.count == self.limit {
            return;
        }
        let d = discs[which];
        let index = self.count as i32;
        self.steps[self.count] = Step { disc: which as i32, kind, time: (time * 1000.0).round() as i32, x: d.x, y: d.y, next: -1, other, speed };
        self.count += 1;
        let last = self.last[which];
        if last != -1 {
            self.steps[last as usize].next = index;
        }
        self.last[which] = index;
    }

    fn knocks(&self, discs: &[Disc], i: usize, event: &mut Event) {
        let d = discs[i];
        for (j, o) in discs.iter().enumerate() {
            if j == i || !o.live || (j < i && self.moving(j)) {
                continue;
            }
            let t = meet_time(o.x - d.x, o.y - d.y, self.vx[j] - self.vx[i], self.vy[j] - self.vy[i], d.radius + o.radius);
            if t >= 0.0 && t < event.time {
                *event = Event { time: t, hit: Hit::Knock, which: i, other: j, ..*event };
            }
        }
    }

    fn walls(&self, walls: &[Wall], d: Disc, i: usize, event: &mut Event) {
        for (w, wall) in walls.iter().enumerate() {
            let mut lx = wall.to_x - wall.from_x;
            let mut ly = wall.to_y - wall.from_y;
            let length = (lx * lx + ly * ly).sqrt();
            if length == 0.0 {
                continue;
            }
            lx /= length;
            ly /= length;
            let mut nx = -ly;
            let mut ny = lx;
            let mut distance = nx * (d.x - wall.from_x) + ny * (d.y - wall.from_y);
            if distance < 0.0 {
                nx = -nx;
                ny = -ny;
                distance = -distance;
            }
            let closing = nx * self.vx[i] + ny * self.vy[i];
            if closing < 0.0 {
                let t = if distance > d.radius { (distance - d.radius) / -closing } else { 0.0 };
                let along = lx * (d.x + self.vx[i] * t - wall.from_x) + ly * (d.y + self.vy[i] * t - wall.from_y);
                if t < event.time && along >= 0.0 && along <= length {
                    *event = Event { time: t, hit: Hit::Wall, which: i, other: w, normal_x: nx, normal_y: ny };
                }
            }
            for (ex, ey) in [(wall.from_x, wall.from_y), (wall.to_x, wall.to_y)] {
                let t = meet_time(d.x - ex, d.y - ey, self.vx[i], self.vy[i], d.radius);
                if t >= 0.0 && t < event.time {
                    *event = Event { time: t, hit: Hit::End, which: i, other: w, normal_x: ex, normal_y: ey };
                }
            }
        }
    }

    fn pockets(&self, pockets: &[Pocket], d: Disc, i: usize, event: &mut Event) {
        for (p, pocket) in pockets.iter().enumerate() {
            let t = meet_time(d.x - pocket.x, d.y - pocket.y, self.vx[i], self.vy[i], pocket.radius + d.radius);
            if t >= 0.0 && t < event.time {
                *event = Event { time: t, hit: Hit::Pocket, which: i, other: p, ..*event };
            }
        }
    }

    /// The earliest event, or `None` when no disc moves.
    fn next(&self, table: &Table, until: f32) -> Option<Event> {
        let mut event = Event { time: until, hit: Hit::Tick, which: usize::MAX, other: usize::MAX, normal_x: 0.0, normal_y: 0.0 };
        let mut moving = false;
        for i in 0..table.discs.len() {
            let d = table.discs[i];
            if !d.live || !self.moving(i) {
                continue;
            }
            moving = true;
            self.knocks(table.discs, i, &mut event);
            self.walls(table.walls, d, i, &mut event);
            self.pockets(table.pockets, d, i, &mut event);
        }
        moving.then_some(event)
    }

    fn advance(&self, discs: &mut [Disc], time: f32) {
        for (i, d) in discs.iter_mut().enumerate() {
            if d.live {
                d.x += self.vx[i] * time;
                d.y += self.vy[i] * time;
            }
        }
    }

    fn slow(&mut self, table: &Table, now: f32) {
        for i in 0..table.discs.len() {
            if !table.discs[i].live || !self.moving(i) {
                continue;
            }
            let rules = table.rules;
            let speed = (self.vx[i] * self.vx[i] + self.vy[i] * self.vy[i]).sqrt();
            let left = speed - (rules.rolling + rules.damping * speed) * rules.tick;
            let keep = if left > rules.stop { left / speed } else { 0.0 };
            self.vx[i] *= keep;
            self.vy[i] *= keep;
            self.add(table.discs, i, Kind::Move, now, -1, 0.0);
        }
    }

    fn knock(&mut self, discs: &[Disc], which: usize, other: usize, now: f32) {
        let a = discs[which];
        let b = discs[other];
        let gap = ((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y)).sqrt();
        let nx = if gap > 0.0 { (b.x - a.x) / gap } else { 1.0 };
        let ny = if gap > 0.0 { (b.y - a.y) / gap } else { 0.0 };
        let closing = (self.vx[which] - self.vx[other]) * nx + (self.vy[which] - self.vy[other]) * ny;
        if closing > 0.0 {
            let impulse = (1.0 + (a.bounce + b.bounce) * 0.5) * 0.5 * closing;
            self.vx[which] -= impulse * nx;
            self.vy[which] -= impulse * ny;
            self.vx[other] += impulse * nx;
            self.vy[other] += impulse * ny;
        }
        self.add(discs, which, Kind::Knock, now, other as i32, closing);
        self.add(discs, other, Kind::Knock, now, which as i32, closing);
    }

    fn bounce(&mut self, table: &Table, event: Event, now: f32) {
        let which = event.which;
        let d = table.discs[which];
        let wall = table.walls[event.other];
        let mut nx = event.normal_x;
        let mut ny = event.normal_y;
        if event.hit == Hit::End {
            let gap = ((d.x - event.normal_x) * (d.x - event.normal_x) + (d.y - event.normal_y) * (d.y - event.normal_y)).sqrt();
            nx = if gap > 0.0 { (d.x - event.normal_x) / gap } else { 0.0 };
            ny = if gap > 0.0 { (d.y - event.normal_y) / gap } else { 0.0 };
        }
        let normal = self.vx[which] * nx + self.vy[which] * ny;
        if normal < 0.0 {
            self.vx[which] = (self.vx[which] - normal * nx) * wall.keep - wall.bounce * normal * nx;
            self.vy[which] = (self.vy[which] - normal * ny) * wall.keep - wall.bounce * normal * ny;
        }
        self.add(table.discs, which, Kind::Wall, now, event.other as i32, -normal);
    }

    fn sink(&mut self, discs: &mut [Disc], which: usize, pocket: usize, now: f32) {
        discs[which].live = false;
        self.vx[which] = 0.0;
        self.vy[which] = 0.0;
        self.add(discs, which, Kind::Pocket, now, pocket as i32, 0.0);
    }
}

/// How a run ended: the steps written and the time it reached.
#[derive(Clone, Copy, Debug)]
pub struct Ending {
    pub steps: usize,
    pub time: f32,
}

/// Strike `cue` at `(speed_x, speed_y)` and write each step to `steps` until every disc stops,
/// `limit` seconds pass or `most` steps are written. A disc still moving at the end gets one more
/// step past `most`, so `steps` holds `most` plus the number of discs.
pub fn run(table: &mut Table, cue: usize, speed_x: f32, speed_y: f32, limit: f32, most: usize, steps: &mut [Step]) -> Ending {
    let count = table.discs.len();
    let mut run = Run { vx: vec![0.0; count], vy: vec![0.0; count], last: vec![-1; count], steps, count: 0, limit: most };
    run.vx[cue] = speed_x;
    run.vy[cue] = speed_y;
    run.add(table.discs, cue, Kind::Move, 0.0, -1, 0.0);

    let mut now = 0.0f32;
    let mut tick = table.rules.tick;
    let reserve = count * 3;
    while now < limit && run.count + reserve < run.limit {
        let Some(event) = run.next(table, tick - now) else {
            break;
        };
        run.advance(table.discs, event.time);
        now += event.time;

        match event.hit {
            Hit::Tick => {
                run.slow(table, now);
                tick = now + table.rules.tick;
            }
            Hit::Knock => run.knock(table.discs, event.which, event.other, now),
            Hit::Wall | Hit::End => run.bounce(table, event, now),
            Hit::Pocket => run.sink(table.discs, event.which, event.other, now),
        }
    }

    for i in 0..count {
        if table.discs[i].live && run.moving(i) {
            run.limit += 1;
            run.add(table.discs, i, Kind::Move, now, -1, 0.0);
        }
    }
    Ending { steps: run.count, time: now }
}
