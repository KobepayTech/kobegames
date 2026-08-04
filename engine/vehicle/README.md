# kv_vehicle

Vehicle dynamics core for the racer, plus the headless bench used to tune it.

Pure C++17, no third-party dependencies, no host-engine dependency. The same
library compiles into the engine as a module and runs on its own in CI.

## Build

```sh
cmake -S engine/vehicle -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Produces `libkv_vehicle.a`, `kv-harness` (tuning bench) and `kv-tests`
(assertion suite). Warnings are errors by default; pass
`-DKV_WARNINGS_AS_ERRORS=OFF` to relax that.

## Try it

```sh
./build/kv-harness --list                       # what it can measure
./build/kv-harness setup                        # corner loads, ride frequencies, power
./build/kv-harness accel                        # 0-100, quarter mile, top speed
./build/kv-harness skidpad                      # peak lateral g, understeer gradient
./build/kv-harness --all --quiet                # every scenario, pass/fail only

./build/kv-harness braking --car engine/vehicle/data/cars/road-awd.car
./build/kv-harness stepsteer --csv /tmp/trace.csv
```

Sweep any parameter without recompiling:

```sh
for bias in 0.55 0.60 0.65 0.70; do
  echo "bias $bias"
  ./build/kv-harness braking --set brakes.bias=$bias --quiet
done
```

`kv-harness --list-params` prints every key the `.car` loader and `--set`
understand. Suspension and tire keys are addressable per axle (`susp.front.*`)
or per corner (`susp.rl.*`).

## Layout

```
include/kv/     public headers - this is the API the engine binding uses
  math.h          Vec3, Quat, Basis, deterministic RNG
  curve.h         piecewise-linear lookup
  tire.h          Magic Formula coefficients and the transient solve
  suspension.h    strut geometry, spring, digressive damper
  powertrain.h    engine, clutch, gearbox, differentials
  aero.h          drag and front/rear downforce with ground effect
  ground.h        the GroundProvider seam - the only thing the core asks of a host
  vehicle.h       the vehicle itself, and Telemetry
  config.h        .car file loader and per-key overrides
src/            implementation
harness/        kv-harness: the scenarios
tests/          kv-tests: assertion suite
data/cars/      example setups
```

## Design notes

Full write-up in [`docs/physics.md`](../../docs/physics.md): frame conventions,
why combined slip uses the similarity method, why the clutch and every
differential are one lock-torque solve, the reference numbers for the GT setup,
and an honest list of what is not modelled yet.

Two things worth knowing before reading the code:

- The frame is **ISO 8855** (+X forward, +Y left, +Z up), not Godot's. Conversion
  happens in the binding layer, never in the core.
- Wheel order is **FL, FR, RL, RR** everywhere.
