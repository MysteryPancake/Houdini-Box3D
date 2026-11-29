<img src="icons/box3d.svg?raw=true" width="64" align="left">

# Houdini Box3D

Houdini wrapper for [Box3D](https://github.com/erincatto/box3d), one of the fastest rigid body solvers currently available.

Currently Box3D runs 5-30x faster than Bullet. Run the [benchmarks](#benchmarks) to see for yourself!

## Why use Box3D?

The Bullet solver is painfully slow and ancient compared to any modern physics engine. I wanted to try something faster.

My choice was split between [Jolt](https://github.com/jrouwe/joltphysics) or [Box3D](https://github.com/erincatto/box3d), two great physics engines designed for games.

I chose Box3D because it [runs faster than Jolt in most benchmarks](https://www.reddit.com/r/godot/comments/1vaxt8q/box3d_extension_for_godot_box3d_vs_jolt_vs_godot/). It's also a new rigid body solver, so it has room to improve.

## Installing

You can download a prebuilt Windows package in the [Releases](../../releases/latest) section.

To install it, put it in your Houdini packages folder:

```shellsession
C:/Users/Username/Documents/houdiniX.Y/packages
```

It only loads in the Houdini version it was built for. For other versions including Linux, see [Building](#building).

> [!CAUTION]
> Most code here is AI generated, as it was made for fun! For my own work, see [Houdini VBD](https://github.com/MysteryPancake/Houdini-VBD).
>
> This isn't normally how I develop software, I just wanted to try it.
>
> If you find any bugs, please report them [here](https://github.com/MysteryPancake/Houdini-Box3D/issues/new).

## Examples

There's a bunch of example scenes you can build, also included in the [Releases](../../releases/latest) section.

1. Run `make_examples.bat --samples` (Linux: `hython tools/examples/make_examples.py --samples`)
2. Open the `examples` folder. There's a bunch of .hip files you can test.

## Bullet vs Box3D

Box3D is a completely different solver to Bullet, but I made it feel like Bullet so it's easy to use.

I recommend using Box3D nodes where possible. Bullet nodes work too, but they get approximated by Box3D equivalents.

Here's some differences you might encounter:

- Box3D constraints are completely different. If you use Bullet constraints, they get converted to Box3D equivalents.
- For compound shapes, Box3D allows prim level attributes like friction, bounce and collision shape.
- Box3D has a simpler sleeping system than Bullet, so the attributes are different. Bullet uses way more attributes.
- Box3D doesn't have a Glue constraint, so I built a Glue system around Box3D. It's still a work in progress.
- Box3D collisions include a Contact Stiffness and Contact Damping Ratio. Lowering the stiffness can stop jittering.
- Box3D is designed to run at 60 FPS, but Houdini runs at 24 by default, so the solver defaults to 2 substeps. Box3D's own substeps are named Constraint Iterations here.

## Documentation

- [Packed objects and constraints](docs/nodes.md)
- [Point attributes](docs/attributes.md)
- [Shapes](docs/shapes.md)
- [Static Objects](docs/static-objects.md)
- [Joints](docs/joints.md)
- [Things to know](docs/notes.md)

## Nodes

| Node | Use |
|---|---|
| Box3D Solver | The solver |
| Box3D Packed Object | Packed geometry as a Box3D object, with Box3D Data's settings on the node |
| Box3D Solver (SOP) | Like RBD Bullet Solver: geometry (packed or not), constraints, proxy and collision in, simulated out |
| Box3D Configure (SOP) | Like RBD Configure: packs geometry and sets Box3D Data's settings on a group of pieces, with material presets |
| Box3D Constraint Properties (SOP) | Like RBD Constraint Properties: sets any Box3D constraint setting on a group of constraints |
| Box3D Data | Per-object settings, for objects made by other nodes |
| Box3D Weld / Spherical / Revolute / Prismatic / Distance / Motor / Parallel / Wheel / Filter / Motion Lock Constraint Relationship | Joint types, used with a Constraint Network |

## Building

Always build "Release" unless you're debugging, and close Houdini before rebuilding.

1. Install CMake, a C++17 compiler, git and Houdini (for the HDK).
2. Clone this repository including the submodules:

```shellsession
git clone --recurse-submodules https://github.com/MysteryPancake/Houdini-Box3D
```

### Windows

1. Open "Houdini X.Y.Z > Command Line Tools" from the Start menu, or 
2. Run `build.bat`, or `cmake -S . -B build -G "Visual Studio 17 2022" -A x64`, then `cmake --build build --config Release`.
3. The DLL is copied to `Documents\houdiniX.Y\dso`.

### Linux

1. Run `g++ cmake git mesa-common-dev libglu1-mesa-dev libxi-dev`.<br>For Red Hat, run `gcc-c++ cmake git mesa-libGL-devel mesa-libGLU-devel libXi-devel`, ideally with the gcc version in your Houdini download.
2. `source /opt/hfsX.Y.ZZZ/houdini_setup`
3. `./build.sh`

The plugin is copied to `~/houdiniX.Y/dso`.

## Packaging

To build and package the plugin into a zip file inside the build folder:

1. `cd build`
2. `cpack -G ZIP -C Release` (`-C Release` is only needed on Windows)

This makes `Box3D-Houdini-<version>-<system>.zip`.

Extract it into `houdiniX.Y/packages` so `Box3D.json` is inside it. It only loads in the Houdini version it was built for.

The zip includes the Box3D Packed Object, Box3D Configure and Box3D Solver SOP nodes if hython was found during the build.

To test the package, remove the copies the build put in `houdiniX.Y/dso` and `otls` folders.

## Testing

For testing, use the "Debug" build instead of the "Release" build.

Debug builds print lots of stuff to the console, which can lag Houdini.

### Houdini tests

Use `test.bat --list` to get a list of tests. By default it runs everything, which is slow.

```shellsession
test.bat test1 test2 test3
```

### C++ tests (no Houdini)

```shellsession
ctest --test-dir build -C Release.
```

### Python tests (no Houdini)

```shellsession
python -I tests/python/test_harness.py
```

## Benchmarks

Use `hython tests/houdini/bench.py --list` to get a list of benchmarks. By default it runs everything, which is slow.

```shellsession
hython tests/houdini/bench.py bench
```
