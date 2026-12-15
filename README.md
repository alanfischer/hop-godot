# hop-godot

A Godot 4 GDExtension that integrates the [hop](https://github.com/alanfischer/hop/) physics engine as a `PhysicsServer3D` backend. Once enabled, Godot's built-in physics nodes (`RigidBody3D`, `StaticBody3D`, `CharacterBody3D`, etc.) run on hop instead of GodotPhysics.

## Related projects

Part of a set of Godot 4 libraries for GoldSrc-style games:

- [goldsrc-godot](https://github.com/alanfischer/goldsrc-godot): BSP/MDL/SPR/WAD loading, PVS, hull data
- **hop-godot**: hop physics as a `PhysicsServer3D` backend, with BSP hull traces
- [pmove-godot](https://github.com/alanfischer/pmove-godot): GoldSrc player movement and client prediction
- [goldnet-godot](https://github.com/alanfischer/goldnet-godot): snapshot replication behind Godot's `MultiplayerAPI`

## Prerequisites

- Godot 4.7+
- CMake 3.22+
- C++17 compiler
- [Zig](https://ziglang.org/) — only for `build.sh`, which uses it as the cross-compiler

## Building

```bash
git submodule update --init --recursive
cmake -B build
cmake --build build
```

That builds for the host platform only. To produce the shipping set of binaries
(macOS universal, Linux x86_64/arm64, Windows, Android — cross-compiled through Zig):

```bash
./build.sh                # default platforms: macos linux windows android
./build.sh macos linux    # or just the ones you want
```

Either way the built libraries land in `addons/hop-physics/bin/`.

## Usage

1. Copy the `addons/hop-physics/` directory into your Godot project's `addons/` folder.
2. In **Project > Project Settings > General > Physics > 3D > Physics Engine**, select **Hop Physics**.
3. Restart the editor. All 3D physics will now use hop.

The extension is deliberately **not** hot-reloadable (`reloadable = false`): recreating the
live server nulls Godot's `PhysicsServer3D` singleton and crashes on the next physics
frame. Rebuilding means restarting the editor.

## GoldSrc BSP hull collision

Maps imported by [goldsrc-godot](https://github.com/alanfischer/goldsrc-godot) ship the
map compiler's own clipnode trees alongside the usual trimesh/convex collision shapes.
When hop sees them it traces the real GoldSrc hulls instead of the shapes, which is what
gives exact plane normals, true 18-unit step-ups, and the same "solid" answers the
original engine gave.

### How a body opts in

goldsrc-godot's BSP importer stamps the metadata; hop reads it. Nothing else is needed —
no per-body setup, no scene changes. The keys are specified in goldsrc-godot's
[metadata contract](https://github.com/alanfischer/goldsrc-godot#metadata-contract): the
stripped BSP as `bsp_data` on the map's root, and `bsp_model`, `bsp_scale` and the optional
`bsp_blocking` on each collision body. hop walks up from a body to find the root's blob, and
takes no default for `bsp_scale`.

A body missing any of this falls back to its normal trimesh/convex shapes, which is also
exactly what default Godot physics does with the same scene. The metadata is purely additive.

The BSP tree itself is loaded once per map and shared (weakly, so unloading the map frees
it) across every body on it; a carrier body's own shape geometry is released once the hull
takes over.

### Hull selection

GoldSrc bakes four hull sizes into the engine, and the compiler expanded the clipnode
trees for exactly those boxes, so a mover is matched to one by its GoldSrc-space size:

| Hull | Box | Used for |
|---|---|---|
| 0 | point | Anything under 32 units wide — traced as a point hull inflated by the mover's own radius (exact, and what GoldSrc does with projectiles). Note hull 0 has no CLIP brushes in it. |
| 1 | 32×32×72 | Standing player |
| 2 | 64×64×64 | Large monster (over 36 units wide) |
| 3 | 32×32×36 | Crouched player |

### Turning it on and off

It is **on by default** whenever the metadata is present. Two switches:

```bash
HOP_NO_BSP_HULLS=1 ./your-game      # boot default only (CI, dedicated servers with no console)
```

```gdscript
# Runtime toggle — takes effect immediately, rebuilding every carrier body already
# in the world (so it is safe to flip mid-map, in either direction).
var server := PhysicsServer3D.get_singleton()
if server.has_method("set_bsp_hulls_enabled"):
    server.call("set_bsp_hulls_enabled", false)
    print(server.call("get_bsp_hulls_enabled"))
```

`has_method` guards are worth keeping: they make the same script work under GodotPhysics,
where the methods do not exist.

In a networked game this flag has to agree on both ends — a client colliding against
different geometry than the server mispredicts every step, so replicate it from the server.

A body turned intangible the usual Godot way (disabling its `CollisionShape3D`s) is
intangible under hulls too — the hull answers to the same switch, so a door that opens by
going non-solid still opens.

## Heightmap hulls

A `HeightMapShape3D` is traced the same way: as a GoldSrc hull, not as triangles. A box
that does not turn is swept as a point, its centre, over the ground grown by its footprint
(`src/hop_heightfield_hull.h`), so its sweep is a walk along the cells it crosses: 30-50x
faster than hop's triangle sweep on a 509x509 terrain. Each footprint a mover brings grows
its own grid on its first trace (a 32x72 player on 16-unit cells: one point a cell, about
2 MB and 60 ms for 509x509). Every footprint gets one; none falls back for its size.

A mover stands as its bounding box, on the highest ground under its footprint, as a GoldSrc
player does: a capsule no longer sinks its round bottom into a slope. The grown grid can sit a
little above the exact ground where slopes meet under a box (a few millimetres at most on
smooth terrain), but never below it.

The triangles still answer what a hull cannot: movers that turn (`rotates_dynamically`), a
heightmap that is rotated in the world, and rays.

The hull works in GoldSrc-sized units (0.025 m), so it keeps a surface gap of DIST_EPSILON,
under a millimetre, as the BSP hulls do. It is on by default:

```bash
HOP_NO_HEIGHTFIELD_HULLS=1 ./your-game   # boot default only
```

```gdscript
var server := PhysicsServer3D.get_singleton()
if server.has_method("set_heightfield_hulls_enabled"):
    server.call("set_heightfield_hulls_enabled", false)  # rebuilds every heightmap body
```

As with BSP hulls, a networked game has to agree on this flag at both ends.

## The same hulls for hop::lite, in fixed16

`hop::lite` takes one traceable for its static geometry. These headers make the BSP's hulls
and a heightfield's grown grids into that, in `hop::fixed16` and with no Godot: the level a
console port (Wanderyn's GBA build) runs its bodies and players against.

| Header | What it is |
|---|---|
| `src/hop_bsp_lite_traceable.h` | `bsp_lite_traceable`: a map's four hulls, traced as GoldSrc does: a box picks its hull by size, its feet at the hull's |
| `src/hop_heightfield_lite_traceable.h` | `heightfield_lite_traceable`: ground grown per hull (`grid(hull)` from the caller), traced as a point; below its water is liquid |
| `src/hop_lite_level.h` | `lite_level`: two of those as one, for a world, the earlier hit; units (40 to the metre by default) and the hull choice |

Positions are metres to `hop::lite` and map units inside. A move that starts a hair inside
one (a player stood in a wall's face) still meets what is ahead of it: the floor under it.
These need a hop whose `hop/lite.h` has `lite::traceable`, which `extern/hop`'s pin
predates; `tests/test_lite_level.cpp` builds against one given as `-DHOP_LITE_INCLUDE=`.

## Project Structure

```
src/                  GDExtension source (PhysicsServer3D implementation)
extern/godot-cpp/     godot-cpp bindings (git submodule)
extern/hop/           hop physics library (git submodule)
addons/hop-physics/   GDExtension plugin (built binaries + .gdextension)
test-project/         Godot project for testing (+ GDScript test suites)
tests/                Standalone C++ tests for the glue code
```

## Tests

C++ tests cover the BSP and heightfield hull traceables and broadphase with no Godot dependency. The trimesh,
heightfield and plane traceables live in hop (`hop/traceables/`) and are tested there:

```bash
cmake -S tests -B tests/build
cmake --build tests/build
ctest --test-dir tests/build --output-on-failure
```

Tests that need a live `PhysicsServer3D` (BSP hull sweeps, `body_test_motion` against a
real hull, projectile behaviour) run headless in the test project:

```bash
godot --headless --path test-project -s res://tests/run_tests.gd
```

Both exit non-zero on failure.

The hop::lite level's test needs a hop with `lite::traceable` (hop's main), and is skipped
without one:

```bash
cmake -S tests -B tests/build -DHOP_LITE_INCLUDE=/path/to/hop/include
```

## Status

Rigid body simulation, character movement, shape/ray queries, `body_test_motion`, and
GoldSrc BSP hull collision work. Soft bodies and some joint types are stubbed out.

## License

MIT — see [LICENSE](LICENSE).
