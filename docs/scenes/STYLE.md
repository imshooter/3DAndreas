# How the scenes of the wiki look

Every 3D scene of the wiki follows these rules, so the pictures read as one set with the route maps
of `docs/routes`. `render.py` holds them as constants; a scene only chooses its place, its camera and
the calls it shows.

## What a scene shows

- The map as the component sees it: the faces of `world.db` around one real place, with no textures.
  Nothing is modelled by hand. A scene that needs an object, a vehicle or a body uses its real
  collision.
- The result of real calls, run on a server and written by `probe.pwn`: a ray stops where the call
  said, a path bends where the call bent it. The numbers under a picture are the ones the call gave.
- One idea a picture. A second result goes into its own picture.
- When what a call finds lies under or inside the map, the scene cuts the map with a vertical plane
  (`cut`) and looks at the section, as a drawing does, rather than showing it through a deck.
- A function of a model shows that model alone, its collision in the colours of the map on a floor of
  hard ground in a grid of metres (`ground`), and what the game draws as its convex hull in violet,
  the shape 3DAndreas keeps of it. When the drawing is the subject, the collision is shown only by its
  edges (`wire`).
- A picture of surfaces gives each surface it names a colour of its own (`palette`), muted to sit with
  the map, and the label of each takes that colour, brighter. The faces of other surfaces keep the
  colours of the map.

## The world

| Part | Colour | Notes |
| --- | --- | --- |
| Background | `#0d1117` | The dark surface of GitHub, as the route maps |
| Road (`ROAD`) | `#2a3350` | |
| Hard ground and walls (`HARD`, default) | `#3a4a72` | |
| Loose ground (`LOOSE`, grass, sand) | `#2f4a4a` | |
| Glass and fences (see through) | `#3a4a72` at 35% | |
| Edges of faces | `#5a6a95`, 1.2 px where the marks are | Shows that it is collision, as in the route maps |

Matte surfaces, a sun from the upper left at 40 degrees and a dim blue sky light, soft shadows. No
fog, no depth of field, no bloom.

## What the call does

| Mark | Colour | Shape |
| --- | --- | --- |
| The query: a ray, a sweep, a route | `#a878ff`, violet as the routes | A tube, a point at each end, a sphere for a sweep |
| Where it was before it stopped | `#a878ff` at 25% | The same shape, faint |
| The answer: a hit, a ground, an end | `#ffffff` | A ring with the background inside, as the ends of a route |
| A direction it gives: a normal, a heading | `#f47230`, orange | An arrow 1 m long |
| A second kind of answer: a refused point, a miss | `#ff5c7a` | A cross |
| The edges of a box a call gives | `#ffffff` | Tubes along its twelve edges |

Marks glow faintly so they read over dark faces. They never hide the world behind them: tubes and
rings only, no filled panels. A mark the map hides, such as the end of a ray inside a wall, still
shows through it at 40%, so every point a label names is on the picture.

## Camera and frame

- 1600 by 900, PNG, a perspective of 35 mm from above at 30 to 45 degrees. A scene gives only the
  side and the height to look from; `render.py` comes as near as keeps every mark on screen with a
  fifth of the width free on each side for the labels.
- Marks keep one size on screen in every picture: tubes 5 px thick, points 12 px, rings 26 px wide,
  arrows 130 px long. A sphere a call sweeps keeps its real size, and where it stops a white line
  goes round it in place of a ring.
- A label names the point (`Start`, `End`, `Hit`) in Segoe UI Semibold 26 px, `#e6edf3`, and under
  it the parameters of the call that fall there. A picture shows the parameters of the function its
  page documents and no other: `A3D_RayCast` has no normal.
- Labels name the parameters of the call where they fall, with the values it took or gave: the
  name in Cascadia Mono SemiBold 24 px (`startX, startY, startZ`, `&x, &y, &z`), the value under it
  in Cascadia Mono 20 px at 70%. What the call takes is violet, what it gives is the colour of its
  mark: white for an answer, orange for a direction. Each label sits in a place round its mark
  that keeps clear of the marks and the other labels, with no box or arrow, only a thin halo of the
  background colour so the edges of the map never cross the letters. At most four a picture.
- No title in the picture: the page has it.

## Files

`docs/scenes/<page>.png`, named after the wiki page that shows it (`A3D_RayCast.png`). A scene is
a section of `scenes.json`; `probe.pwn` prints what the calls gave, `worlddb.py` cuts the map round
the place, `render.py` draws it with Blender and `label.py` puts the labels on. `scenes.sh` does
all of it for the scenes named. The same inputs give the same picture.
