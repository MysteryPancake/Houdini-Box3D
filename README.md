<img src="./package/box3d.svg?raw=true" width="64" align="left">

# Houdini Box3D

Houdini wrapper for [Box3D](https://github.com/erincatto/box3d), one of the fastest rigid body solvers currently available.

Currently Box3D runs 2-75x faster than Bullet. Run the [benchmarks](#benchmarking) to see for yourself!

<img src="./docs/images/pig_pile.webp" width="500">

## Why this exists

The Bullet solver is painfully slow compared to any modern physics engine. I wanted to try something faster.

Between [Jolt](https://github.com/jrouwe/joltphysics) and [Box3D](https://github.com/erincatto/box3d), I chose Box3D because it [runs faster than Jolt](https://www.reddit.com/r/godot/comments/1vaxt8q/box3d_extension_for_godot_box3d_vs_jolt_vs_godot/) in most benchmarks.

It's also a new rigid body solver, so it has room for new features and further improvement.

## Installing

You can download a prebuilt Windows package in the [Releases](https://github.com/MysteryPancake/Houdini-Box3D/releases/latest) section.

To install it, unzip it and put it in your Houdini packages folder: `C:/Users/<username>/Documents/houdiniX.Y/packages`

It only loads in the Houdini version it was built for. For other versions including Linux, see [Building](#building).

> [!CAUTION]
> Most code here is AI generated, as it was made for fun! For my own work, see [Houdini VBD](https://github.com/MysteryPancake/Houdini-VBD).
>
> This isn't normally how I develop software, I just wanted to try it.
>
> If you find any bugs, please report them [here](https://github.com/MysteryPancake/Houdini-Box3D/issues/new).

## Examples

There's a bunch of example scenes you can build, also included in the [Releases](https://github.com/MysteryPancake/Houdini-Box3D/releases/latest) section.

### Windows

This needs Python on your PATH.

```shellsession
make_examples.bat
```

### Linux

```shellsession
hython tools/examples/make_examples.py
```

Then open the `examples` folder. There's a bunch of .hip files you can test.

## Bullet vs Box3D

Box3D is a completely different solver to Bullet, but I made it feel like Bullet so it's easy to use.

I recommend using Box3D nodes where possible. Bullet nodes work too, but they get approximated by Box3D equivalents.

Here's some differences you might encounter:

- Box3D constraints are completely different. If you use Bullet constraints, they get converted to Box3D equivalents.
- For compound shapes, Box3D allows prim level attributes like friction, bounce and collision shape.
- Box3D has a simpler sleeping system than Bullet, so the attributes are different. Bullet uses way more attributes.
- Box3D doesn't have a Glue constraint, so I built a Glue system around Box3D. It's still a work in progress.
- Box3D collisions include a Contact Stiffness and Contact Damping Ratio. Lowering the stiffness can stop jittering.
- Box3D is designed to run at 60 FPS, but Houdini runs at 24 by default, so the solver defaults to 3 substeps. Box3D's own substeps are named Constraint Iterations here.

## Documentation

All the nodes also come with a help page. You can view it by pressing the `?` icon in the Parameter Editor.

- [Packed objects and constraints](docs/nodes.md)
- [Point attributes](docs/attributes.md)
- [Shapes](docs/shapes.md)
- [Static Objects](docs/static-objects.md)
- [Joints](docs/joints.md)
- [Things to know](docs/notes.md)

## Nodes

### SOP level

| Node | Use |
|---|---|
| Box3D Solver | Equivalent to the RBD Bullet Solver, runs the Box3D solver DOP |
| Box3D Configure | Equivalent to RBD Configure, used to add Box3D point attributes |
| Box3D Constraint Properties | Equivalent to RBD Constraint Properties, used to add Box3D constraint attributes |

### DOP level

| Node | Use |
|---|---|
| Box3D Solver | Equivalent to the Bullet Solver, used to run a Box3D simulation |
| Box3D Packed Object | Equivalent to RBD Packed Object, used to import packed points to use with the solver |
| Box3D Data | Equivalent to Bullet Data, used to store object level data and defaults |
| Box3D Weld Constraint Relationship | Rigidly connects two bodies, like welding two objects together. |
| Box3D Spherical Constraint Relationship | Connects two bodies at a point, allowing free rotation, like a ball joint. |
| Box3D Revolute Constraint Relationship | Allows rotation around a single axis, like a hinge. |
| Box3D Prismatic Constraint Relationship | Allows translation along a single axis, like a slider. |
| Box3D Distance Constraint Relationship | Maintains a fixed distance between two bodies, like a rigid rod. |
| Box3D Motor Constraint Relationship | Drives relative linear or angular movement. |
| Box3D Parallel Constraint Relationship | Keeps two bodies' local Z axes parallel, like a parallel linkage. |
| Box3D Wheel Constraint Relationship | Simulates a wheel with suspension and rotation. |
| Box3D Filter Constraint Relationship | Prevents two connected bodies from colliding. |
| Box3D Motion Lock Constraint Relationship | Locks selected translational or rotational degrees of freedom. |

## Building

Always build "Release" unless you're debugging, and close Houdini before rebuilding.

1. Install CMake, a C++17 compiler, git and Houdini (for the HDK).
2. Clone this repository including the submodules:

```shellsession
git clone --recurse-submodules https://github.com/MysteryPancake/Houdini-Box3D
```

### Windows

```shellsession
build.bat
```

Or

```shellsession
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

The DLL is copied to `C:/Users/<username>/Documents/houdiniX.Y/dso`.

### Linux

```shellsession
g++ cmake git mesa-common-dev libglu1-mesa-dev libxi-dev
source /opt/hfsX.Y.ZZZ/houdini_setup
./build.sh
```

For Red Hat:

```shellsession
gcc-c++ cmake git mesa-libGL-devel mesa-libGLU-devel libXi-devel
source /opt/hfsX.Y.ZZZ/houdini_setup
./build.sh
```

Ideally with the gcc version in your Houdini download.

The plugin is copied to `~/houdiniX.Y/dso`.

## Packaging

To build and package the plugin into a zip file inside the build folder:

```shellsession
cd build
cpack -G ZIP -C Release
```

This makes `Box3D-Houdini-<version>-<system>.zip`. `-C Release` is only needed on Windows.

Extract it into `houdiniX.Y/packages` so `Box3D.json` is inside it. It only loads in the Houdini version it was built for.

The zip includes the Box3D Packed Object, Box3D Configure, Box3D Constraint Properties and Box3D Solver SOP nodes if hython was found during the build.

To test the package, remove the copies the build put in `houdiniX.Y/dso` and `otls` folders.

## Testing

For testing, build with debug logging (`build.bat debug` or `./build.sh debug`). It's still a Release build.

Debug logging prints lots of stuff to the console, which can lag Houdini.

### Houdini tests

The test and benchmark scripts need Python on your PATH.

Use `test.bat --list` to get a list of tests. By default it runs everything, which is slow.

```shellsession
test.bat test1 test2 test3
```

### C++ tests (no Houdini)

```shellsession
ctest --test-dir build -C Release
```

### Python tests (no Houdini)

```shellsession
python -I tests/python/test_harness.py
```

## Benchmarking

Use `bench.bat --list` to get a list of benchmarks. By default it runs everything, which is slow.

```shellsession
bench.bat bench1 bench2 bench3
```

Each benchmark keeps its own results, so you can run one again without the others. The chart is saved to `tests/houdini/out/bench/latest.svg` and `docs/images/benchmark.svg`.

Add `--hip-only` to save the benchmarks as .hip files in `examples/bench` instead, with the Box3D DOP and SOP solvers and Bullet side by side.

<img src="./docs/images/benchmark.svg">
