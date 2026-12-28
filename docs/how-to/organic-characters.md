# Organic characters

Operators for figures, busts and creatures. Z is up and the front of a model faces -Y.
Every example below is in [`examples/characters`](../../examples/characters); render one with

```bash
sculta eval --scene --view iso --size 1200 --aa --render out.png examples/characters/01_painted_blends.sculta
```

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
