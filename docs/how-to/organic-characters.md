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
