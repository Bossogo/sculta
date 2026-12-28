# Organic characters

Operators for figures, busts and creatures. Z is up and the front of a model faces -Y.
Every example below is in [`examples/characters`](../../examples/characters); render one with

```bash
sculta eval --scene --view iso --size 1200 --aa --render out.png examples/characters/01_painted_blends.sculta
```

| | In the default build |
| --- | --- |
| [Smooth blends](#smooth-blends) | Yes |
| [Drawing on surfaces](#drawing-on-surfaces) | Yes |
| [Glow and soft light](#glow-and-soft-light) | Yes |
| [Skeletons](#skeletons) | No. Build with `--features characters` |
| [Hair and cloth](#hair-and-cloth) | No. Build with `--features characters` |
| [All together](#all-together) | No. Build with `--features characters` |

## Smooth blends

```text
body = _torso | smooth_add(_arm, 5) | smooth_cut(_socket, 2)
```

`smooth_add(other, r)`, `smooth_cut(other, r)` and `smooth_intersect(other, r)` join two parts with a fillet of radius `r`.

What the result keeps from both parts:

| | Kept | Where the parts meet |
| --- | --- | --- |
| `vcolor` paint | Yes, exported as glTF `COLOR_0` and drawn in previews | Mixes smoothly across the blend |
| `mat` materials | Yes, one per face | A clean line along the middle of the blend |
| Tags | Yes, next to the `smooth` tag of blended faces | The nearest part's tags |
| UVs, analytic surfaces | No. They do not describe the blended surface, so run `unwrap()` afterwards | |

- glTF gives each face one material, so two materials cannot fade into each other. Paint both parts with `vcolor` when you want a soft change of color.
- Vertex colors multiply the material color, as in glTF. An unpainted part counts as white.
- An unpainted cutter leaves the body's color alone. Paint the cutter to color the hollow.

### Voxel size and speed

```text
hand = hand | smooth_add(_finger, 1.2, voxel_size=0.3)
```

- Only the area where the two parts meet is re-meshed. Every other face, with its exact position, stays as it was. A chain of small blends on a large body costs time for the seams, not for the body.
- `voxel_size` is the size of the new faces. A third of the radius or less gives a round fillet. Leave it out and Sculta picks `r / 3`, but never finer than 1/400 of the size of both parts together.
- Parts that look round because their normals are smoothed blend as round shapes: the seam bulges out between their corners instead of showing every facet.
- Blended parts rarely need `smooth(angle=...)` against stray crease lines any more. In previews, the faces of a blend get a line only where they meet at more than 50 degrees.
- Two bodies that do not touch are put together unchanged.
- Parts that are open, inside out or pass through themselves are still re-meshed as a whole, on a grid of at most 96 cells per axis. Repair them first when detail matters.

[`02_fine_blends.sculta`](../../examples/characters/02_fine_blends.sculta) builds a hand from 10 blends and carves its nails with 5 more, down to a voxel size of 0.2 mm on a 137 mm part.

![A hand made from fine blends](../../examples/characters/02_fine_blends.png)

[`bench/blend/bench_blend.py`](../../bench/blend/bench_blend.py) times 19 blends on a 300-unit figure:

| 4-core Intel Xeon 2.3 GHz, Linux | v0.5.1 | Now |
| --- | --- | --- |
| All cores | 3830 ms | 750 ms (5.1x) |
| One core | 3930 ms | 1345 ms (2.9x) |

v0.5.1 also ignored voxel sizes below 1/96 of the part, so it did that work with cells up to 6 times larger than asked for.

## Drawing on surfaces

`imprint` with a color draws a 2D shape onto a curved surface, as a slide projector would. Eyes, brows, a mouth line or a badge need no parts of their own that are cut from the face and moved outward.

```text
head = head
 | imprint(eye, color=(0.96, 0.95, 0.93), tag="eye")
 | imprint(circle2d(3, at=(7, 2)), faces="eye", tag="iris", color=(0.2, 0.6, 0.55))
 | imprint(bezier([(3, 7), (6, 10), (10, 10), (13, 7)]), width=[1.3, 1.8, 1.2, 0], color=(0.2, 0.1, 0.1))
```

| Argument | |
| --- | --- |
| shape (first) | A 2D profile such as `circle2d(...)` or a list of points, a region with holes, a list of shapes, or `text(...)`. Where shapes of one list overlap, they cut a hole. A curve of `(x, y, z)` points is drawn where it is seen |
| `dir="front"` | The side it is seen from: `front`, `back`, `left`, `right`, `top`, `bottom`, or the vector toward the viewer |
| `at=(0, 0, 0)` | Where the zero point of the shape goes. From the front, the first coordinate is X and the second is Z. On every side the shape reads as the viewer sees it. From the top and bottom, X points right |
| `color=(r, g, b[, a])` | The new color. Everything else about the material stays |
| `width=` | Draws along the curve with a brush. A list such as `[0, 2, 0]` spreads several widths over the length, and 0 at an end gives a point |
| `faces=` | Draws on these faces only |
| `tag=` | Names the drawn area, so that later steps can use it |

- The outline becomes a line of edges in the mesh. It stays crisp at any distance and on coarse parts, and it needs no texture or UVs. Only faces along the outline are split, about 1,000 to 5,000 new ones for each shape.
- Only what is visible from that side is drawn on. The back of the head stays clean, and so does whatever a nose hides.
- The part stays watertight, and flat faces keep their exact shape. On a coarse part with smooth shading, new corners follow the round shape that the shading shows.
- Draw the iris with `faces="eye"` after an eye with `tag="eye"`, and it ends at the lids.
- `| mat("glow", emissive=(0.2, 0.9, 0.9), faces="iris")` gives a drawn area any other material.
- Finish blending first, then draw. `smooth_add` afterwards keeps the drawing, but not its crisp border inside the blend. `pose` keeps all of it.
- Without `dir`, `at`, `width` and `color`, `imprint(shape, faces=top)` works as before: it splits flat faces exactly and leaves their color alone.

[`04_drawn_face.sculta`](../../examples/characters/04_drawn_face.sculta) draws a whole face in 12 steps.

![A face drawn onto a plain head](../../examples/characters/04_drawn_face.png)

## Glow and soft light

One line anywhere in a script changes how its previews look. Without it they stay as they are.

```text
studio(light="soft", bloom=1, background="dark")
core = sphere(4) | mat("core", color=(1, 0.5, 0.2), emissive=(1, 0.4, 0.1), emissive_strength=4)
```

| Argument | |
| --- | --- |
| `light="soft"` | A wide lamp and a bright dome instead of the studio lights. Parts cast soft shadows, and folds and gaps get darker by themselves. `"studio"` is the default |
| `bloom=1` | How far materials with `emissive` glow into their surroundings, from 0 (off) to 10. The glow is as strong as `emissive_strength` says: twice the strength, twice the light |
| `background=` | `"dark"` or a color `(r, g, b)`. A glow hardly shows on the light studio background |
| `lines=` | Edge lines and silhouettes. Off with soft light and on without it, unless you set it |

- It works in shaded previews of every named view, for one part or the whole scene. The `section`, `wire` and `scale` modes and `sculta render --camera` keep the plain look.
- Only visible faces glow. A lamp behind a wall does not shine through it, and one inside glass does.
- The glow is added to the picture, so it does not light up other parts. With `transparent` output it brings its own opacity.
- Soft light always smooths edges like `--aa`, up to 2048 pixels. A scene of 40,000 faces takes about 0.3 s more on a 4-core machine.
- It belongs to the preview only. Exports carry the same `emissive` materials with or without it.

[`05_glow_and_soft_light.sculta`](../../examples/characters/05_glow_and_soft_light.sculta) in the plain studio view, and with the line above. The strength of the crystals doubles from left to right.

![A golem in the plain view and with glow and soft light](../../examples/characters/05_glow_and_soft_light.png)

## Skeletons

A skeleton is a set of named joints. Model the body once, standing straight, then turn the joints: the body follows, and other parts can ride on its bones.

The project keeps rigging out of its core, so this is a Cargo feature. It adds nothing to the default build:

```bash
cargo build --release -p sculta-cli -p sculta-mcp --features characters
```

```text
rig = skeleton([
  ("hips", (0, 0, 96)), ("chest", "hips", (0, 0, 114)), ("head", "chest", (0, 0, 150), (0, 0, 176)),
  ("arm_l", "chest", (15, 0, 138)), ("fore_l", "arm_l", (33, 0, 120)), ("hand_l", "fore_l", (50, 0, 103), (56, 0, 97))])

pose1 = rig | turn("chest", (5, 0, -15)) | reach("hand_l", (20, -40, 130), bend=(1, 0, -0.5))
body = body | pose(pose1)
dagger = dagger | attach(pose1, "hand_l")
```

| Helper | What it does |
| --- | --- |
| `skeleton([...])` | The joints of the rest pose. The first bone is `(name, (x,y,z))`, every other `(name, parent, (x,y,z))`. Give the last bone of a limb, and the head, a tip as fourth item |
| `rig \| turn(name, (rx,ry,rz))` | Turns a joint and everything below it, in degrees about the X, Y and Z of the rest pose, in the order of `rot`. Also `turn(name, 45, axis=(1,0,0))` and `turn([(name, (rx,ry,rz)), ...])`. Turns add up |
| `rig \| turn("hips", (0,0,0), move=(x,y,z))` | Moves the whole skeleton. Only the first bone can move |
| `rig \| reach(name, (x,y,z), bend=, hold=false)` | Puts a hand or foot at a point by turning the two bones above it. `bend` is the direction the elbow or knee points to. `hold=true` keeps the direction of the hand or foot itself |
| `part \| pose(rig, bones=)` | Bends a watertight part along with the skeleton |
| `part \| attach(rig, name, origin=false)` | Moves a rigid part with a bone. Model it on the straight body, or around `(0,0,0)` with `origin=true` |
| `joint(rig, name, offset=)` | Where a joint is in the pose, as a point for `move(...)` or a path |

A skeleton is a value: `rig` keeps its rest pose, and every `turn` or `reach` gives a new one. `sculta spec --topic characters` prints a short version of this table.

What to expect from `pose`:

- The outside of an elbow or knee is rounded with the thickness of the limb, and the inside folds without crossing itself. The part stays closed: `WT=ok NM=0 B=0`.
- Paint, materials, UVs and tags stay on their faces. Faces are split near the bends, so a coarse limb still bends round. Analytic surfaces are dropped.
- Turn the trunk first and let hands and feet `reach` afterwards. A hand that already reached moves along when the chest turns.
- A target that is too far away stretches the limb toward it and gives a warning with the missing distance.
- Bends of up to about 120 degrees at elbows and knees, and 90 degrees at shoulders and hips, look clean. When a pose presses parts of the body through each other, strict mode stops with the place.
- For a deeper bend, pose the limb as a part of its own and join it afterwards. The blend then follows the pose:

```text
body = (_trunk | pose(pose1)) | smooth_add(_arm | pose(pose1, bones="arm_l"), 4)
```

`bones="arm_l"` stands for that bone and everything below it, `bones=["arm_l", "fore_l"]` for just those. Without it, the skin near another bone follows that bone.

Poses are static. There is no animation and no skinned glTF export.

[`03_skeleton_pose.sculta`](../../examples/characters/03_skeleton_pose.sculta) models one body and shows it in the rest pose and in a lunge, with boots on its feet and a dagger in its hand.

![One body in its rest pose and in a lunge](../../examples/characters/03_skeleton_pose.png)

## Hair and cloth

Three helpers for the parts that take the most hand work. They follow rules, not physics: nothing falls or collides, and the same `seed` always gives the same result. They are in the same Cargo feature as skeletons.

### Hair

```text
hair = head | hair([
  [(-3, -1, 80), (-14, -9, 74), (-19, -12, 58), (-21, -10, 40)],
  [(0, -2, 80), (0, -14, 76), (0, -22, 62)],
  [(3, -1, 80), (14, -9, 74), (19, -12, 58), (21, -10, 40)]], count=20, clump=0.6, seed=3)
 | mat("hair", color=(0.24, 0.12, 0.10))
```

A guide is a list of points from the root of a lock to its tip. Put guides side by side, and the locks fill the space between them. Where a guide runs near the head, the locks lie on the scalp across their whole width, so a guide only has to be roughly right. Where it leaves the head, they follow it. All locks come out joined into one watertight part, and the head stays as it is.

| Argument | |
| --- | --- |
| `count=12` | How many locks, up to 512. A single guide makes one lock |
| `clump=0.4`, `clumps=` | How far the tips of neighboring locks run together, 0 to 1, and into how many clumps. One for every four locks without `clumps` |
| `length=1` | Length in lengths of the guides. Beyond the end of a guide a lock goes straight on |
| `vary=0.2` | How different the locks are in length, width and place, 0 to 1 |
| `seed=0` | Another number gives another variant |
| `width=`, `thickness=` | Size of a lock at its widest. By default wide enough to leave no gaps, and a quarter of that thick |
| `closed=true` | Guides all around the head: the gap from the last to the first is filled as well |
| `segs=18` | Pieces along a lock |

Bangs, sides and back look best as separate calls with their own guides. Guides that lie on opposite sides of the head need others between them. 20 locks take about 0.1 s.

### Creases

```text
bend = [joint(rig, "arm_l"), joint(rig, "fore_l"), joint(rig, "hand_l")]
sleeve = sleeve | pose(rig) | creases(bend, count=6, seed=5)
```

Presses folds into a bent sleeve or trouser leg. They meet on the inside of the bend, spread around the limb like a fan, and fade out where the cloth is taut. The three points are the middle of the limb above the bend, at it, and below it. They can come from a skeleton or be typed in.

- `depth=` is the depth of the deepest crease. Without it, a sharper bend gets deeper ones. `reach=` is how far from the joint they end, by default three times the radius of the limb.
- Only the limb itself gets creases, not a trunk or leg beside it. `faces="sleeve"` also keeps them off faces without that tag.
- Both sides of a thin sleeve move alike, so it keeps its thickness.
- Paint, materials, UVs and tags stay. Faces are split where creases need them: expect 10,000 to 40,000 for one elbow.

### Hanging cloth

```text
skirt = [(12*sin(2*pi*i/16), -9*cos(2*pi*i/16), 73) for i in range(16)]
 | drape(33, folds=13, flare=20, thickness=0.8, over=body, seed=3, closed=true)
```

Hangs a panel from a line of points: a cape or the tail of a coat from an open line, a skirt from a closed one. The folds start flat at the line and are deepest at the hem.

| Argument | |
| --- | --- |
| length (first) | How far it hangs down |
| `folds=8`, `depth=` | How many folds, and how far they stand out at the hem. By default a third of the space there is for each |
| `flare=0` | Degrees by which the cloth leans outward |
| `over=` | A part, or a list of parts, that the cloth must keep off. Where they stand out, it lies over them. The top edge always stays on the line |
| `gap=0`, `thickness=` | Space between the cloth and those parts, and how thick the cloth is |
| `dir=(0, 0, -1)` | Where it hangs to. Tilt it for wind |
| `closed=false`, `seed=0` | Joins the last point to the first; another variant |

When folds would run into each other, both cloth helpers make them shallower and say so in a warning.

[`06_hair_and_cloth.sculta`](../../examples/characters/06_hair_and_cloth.sculta) shows all three.

![A head with hair, a creased sleeve, and a figure with a cape over a skirt](../../examples/characters/06_hair_and_cloth.png)

## All together

[`07_lamplighter.sculta`](../../examples/characters/07_lamplighter.sculta) is a small figure that uses everything on this page. It is 14 parts and 110 lines, and builds in about 2 s on a 4-core machine. Some things it does that are worth copying:

- Coat, hands and trousers are one blended body, each with a material of its own. No limb is cut apart to color it.
- The coat is drawn on before the pose, and creases come last: `_body | imprint(...) | pose(...) | creases(...)`.
- The head is modelled around the origin with its face and hair, and then put on its bone with `attach`. The lantern uses `joint(...)` instead, so that it hangs straight down in any pose.
- Cloth starts at points around a joint, so belt, coat tails and collar follow the pose.

![A small lamplighter with a glowing lantern](../../examples/characters/07_lamplighter.png)
