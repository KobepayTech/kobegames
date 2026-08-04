# kobegames

Racing game built on a fork of Godot.

## What is here

| Path | What it is |
| --- | --- |
| `engine/vehicle/` | Vehicle dynamics core — suspension, Pacejka tires, powertrain, aero — plus the headless bench that tunes it |
| `docs/physics.md` | How the handling model works, what it deliberately does not model, and the reference numbers |

## Getting started

```sh
cmake -S engine/vehicle -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

./build/kv-harness --all          # drive the reference car through every scenario
```

See [`engine/vehicle/README.md`](engine/vehicle/README.md) for the bench.

## Approach

The vehicle core is written as a standalone C++17 library with no dependency on
the engine. It reaches the world through a single raycast interface, so the same
code runs inside the game and inside a headless test bench. That means handling
can be measured — stopping distance, understeer gradient, yaw rise time — instead
of only being felt, and a regression fails CI in under two seconds rather than
surfacing as a car that "feels wrong" three weeks later.

## Attribution

Godot Engine is MIT licensed. Any build distributed from a Godot fork has to ship
the Godot copyright notice and licence text, and the engine should be credited in
the game's credits screen. That is a condition of the licence, and it is cheap to
comply with and expensive to skip.
