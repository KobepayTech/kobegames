# Vehicle physics core

The handling model for the racer. It is a standalone C++17 library with no
dependency on any host engine: the same code compiles into the forked Godot
build as a module and runs headless in the tuning bench.

- Sources: `engine/vehicle/`
- Public headers: `engine/vehicle/include/kv/`
- Tuning bench: `engine/vehicle/harness/` (`kv-harness`)
- Assertion suite: `engine/vehicle/tests/` (`kv-tests`)

## Why it is engine-independent

The core touches the outside world through exactly one interface,
`kv::GroundProvider` in `include/kv/ground.h`:

```cpp
GroundHit raycast(const Vec3 &origin, const Vec3 &dir, real maxDistance) const;
```

The harness implements it with analytic surfaces; the engine binding will
implement it with a scene-space query. Nothing else in the core knows what a
scene tree, a node, or a rendering frame is. That keeps three things true at
once: handling can be tuned without launching the game, the model can be
regression-tested in CI in under two seconds, and a future engine change cannot
silently alter how the car drives.

## Coordinate frame

The core is **ISO 8855** throughout: **+X forward, +Y left, +Z up**,
right-handed. Godot is +X right, +Y up, −Z forward. The binding layer converts
at the boundary with the proper rotation

```
godot.x = -kv.y      kv.x = -godot.z
godot.y =  kv.z      kv.y = -godot.x
godot.z = -kv.x      kv.z =  godot.y
```

Wheel order is fixed everywhere: `0 = FL, 1 = FR, 2 = RL, 3 = RR`.

Sign conventions that matter, because they are where this class of code
usually goes wrong:

| Quantity | Positive means |
| --- | --- |
| Steer angle | left turn |
| Slip angle `α` | tire generating force toward +Y (left) |
| Slip ratio `κ` | wheel spinning faster than the road, i.e. driving |
| Camber `γ` | top of the wheel leaning toward +Y (ISO inclination) |
| Static toe | toe-**in** on both sides |
| Suspension compression | strut shortening |
| Pitch torque about +Y | nose-down |

## Solver structure

`Vehicle::step()` subdivides the caller's frame into fixed substeps at
`substepRate` (default 1 kHz) and runs this order:

1. **Steering** — rack slew limit, speed-sensitive lock reduction, Ackermann
   split, static toe and bump steer.
2. **Suspension** — one raycast per corner, spring + digressive damper + bump
   stops + anti-roll bar, giving the normal load `Fz`.
3. **Tires** — contact-patch velocities, camber against the contact plane, then
   the Magic Formula for `Fx`, `Fy`, `Mz`.
4. **Driveline** — traction control, ABS modulation, brake torque, then engine →
   clutch → gearbox → differentials, then wheel spin integration.
5. **Rigid body** — sum forces and torques, semi-implicit Euler for the
   translation, Euler's equations about the principal axes for the rotation.

Cost is about **46 µs per car per 60 Hz frame** at 1 kHz substeps on one core,
so a 20-car grid is under a millisecond.

## Tire model

Pure-slip `Fx0` and `Fy0` follow **Magic Formula 5.2** with the standard
coefficient names (`PDX1`, `PKY2`, `PEY3`, …), so a measured `.tir` dataset can
be dropped in later without touching the equations.

**Combined slip** uses the normalised-slip-vector method rather than MF's
G-factor set. Each pure curve is evaluated at the combined slip magnitude and
projected back onto its own axis:

```
nsx = κ / κ_peak            nsy = tan α / tan α_peak
ρ   = |(nsx, nsy)|
Fx  = |nsx|/ρ · Fx0(sign · ρ·κ_peak)
Fy  = |nsy|/ρ · Fy0(sign · atan(ρ·tan α_peak))
```

This traces a correct friction ellipse at `ρ = 1`, reproduces the pure curves
exactly on-axis, needs no extra coefficients, and degrades gracefully instead of
going non-physical when a coefficient sits outside its fitted range. The peak
slip locations come from a short Newton solve on the MF peak condition rather
than a fitted constant, so they stay correct as load changes.

**Transient response** is a contact-patch deflection model, not a first-order
lag on slip:

```
u̇x = Vsx − |Vcx|/σx · ux        κ' = ux/σx
u̇y = Vsy − |Vcx|/σy · uy        α' = −atan(uy/σy)
```

integrated semi-implicitly, which is unconditionally stable. The important
property is that it stays valid down to **zero forward speed** — that is what
lets a parked car sit still on a slope instead of creeping, which the `hillhold`
scenario asserts. A first-order lag on slip divides by speed and cannot do this.

Aligning torque uses a simplified pneumatic trail that collapses as the slip
angle saturates. That collapse is the cue a driver feels through the wheel just
before the front axle lets go, so it is worth having even in reduced form; it is
also what a force-feedback layer should be driven from (`Telemetry::steeringTorque`).

## Suspension

Each corner is a single sliding strut driven by a raycast, not a solved linkage.
For a racer that is the right trade: it captures load transfer, roll stiffness
distribution and camber gain — everything that changes how the car handles —
without a constraint solver in the inner loop. Kinematics a linkage would give
for free (bump steer, camber curves) are supplied as explicit curves instead,
which is also the form a vehicle dynamicist hands them over in.

Dampers are bilinear digressive with independent bump and rebound, matching a
real adjustable damper. `buildSymmetricCorners()` derives spring rates from
target **ride frequencies** and damper rates from **damping ratios**, because
those are the parameters people actually specify. It also places the strut tops
so the body origin lands exactly at the requested `cogHeight` above the ground at
static ride height — CoG height is the single number that sets how much load the
car transfers, and it should not be an accident of the strut geometry.

## Powertrain

Engine, clutch, gearbox and both differentials share one idea: a **lock-torque
solve**. Compute the torque that would make two inertias reach the same speed by
the end of the step, then clamp it to what the coupling can physically transmit.

```
T = [ (ωB − ωA)/dt + aB_free − aA_free ] / (1/JA + 1/JB)
```

Below the clamp the coupling is locked and behaves rigidly with no numerical
stiffness; above it, it slips at exactly the right torque. An open diff, a
clutch-pack LSD, a viscous coupling and a spool are then the same code path with
different clamp values, and the clutch is the same solve again with the driveline
referred to the gearbox input.

The auto-clutch closes on **gearbox input speed**, not engine speed. At a
standstill the input is stopped, so the clutch is open and the engine cannot be
dragged down; it feeds in as the car rolls. A throttle term supplies the launch
bite that a driveline-speed signal alone never would.

## Known limitations

Stated plainly, because each one is a decision rather than an oversight.

- **No unsprung mass.** The tire sidewall is not a second spring in series with
  the strut. Solving a massless series spring quasi-statically is unstable
  whenever strut + anti-roll bar is stiffer than the tire — exactly where a race
  setup lives — and it showed up as a wheel lifting at a standstill. The correct
  fix is a real unsprung-mass state per corner (a ~13 Hz mode, comfortably inside
  a 1 kHz step); until then the sidewall only affects effective rolling radius,
  and kerb strikes are harsher than they should be.
- **Single-ray contact.** A wheel is a point, so kerb edges and potholes narrower
  than the contact patch are felt as steps. A multi-ray or shapecast contact is
  the upgrade path, and it lives entirely behind `GroundProvider`.
- **No chassis collision.** Only the wheels touch the world.
- **No tire thermal or wear model.** `gripScale` is the hook for one.
- **Combined slip is the similarity method**, not MF's fitted G-factors. Accurate
  in shape, not a substitute for a full combined-slip fit if one is ever bought.
- **Aerodynamic yaw stiffness is not modelled** — the pressure centre is taken at
  the CoG in plan view.
- **Explicit coupling between wheel spin and driveline.** The lock solve treats
  wheels as free within the step. At 1 kHz this is not visible; at much lower
  substep rates it would be.
- **Determinism is per-build.** Identical inputs reproduce identical results in
  one binary, which the `determinism` scenario asserts bit-exactly. Cross-platform
  bit equality is *not* claimed: the core uses `double` and transcendental
  functions whose last bit varies by libm. Lockstep networking would need a fixed
  or soft-float pass first.

## Tuning bench

```
kv-harness <scenario> [options]
kv-harness --list             # scenarios
kv-harness --list-params      # every key the .car loader understands
```

| Scenario | Measures |
| --- | --- |
| `setup` | corner loads, static travel, ride frequencies, power, downforce |
| `tirecurve` | pure-slip `Fx`/`Fy` sweeps at four loads, peak µ, load sensitivity |
| `accel` | 0–100, 0–200, quarter mile, trap speed, top speed |
| `braking` | stopping distance and time, peak/average g, how close ABS let a wheel lock |
| `coastdown` | drag and rolling-resistance validation |
| `skidpad` | constant-radius sweep: max sustained lateral g, understeer gradient |
| `stepsteer` | yaw rise time, overshoot, yaw rate gain |
| `hillhold` | car on the brakes on a slope; must not creep |
| `soak` | long random-input run over rough ground; must stay finite |
| `determinism` | same seed twice; states must match exactly |

Any parameter can be swept from the shell without recompiling:

```sh
for ramp in 0.2 0.35 0.5 0.65; do
  kv-harness skidpad --set diff.rear.powerRamp=$ramp --quiet
done
```

`--csv <path>` writes the full trace (or, for `skidpad`, the sweep table) for
plotting.

Reference numbers for the built-in GT setup, as a regression baseline:

| | |
| --- | --- |
| Static weight distribution | 45.0 % front |
| Ride frequencies | 3.15 Hz front / 3.45 Hz rear |
| 0–100 kph | 4.41 s |
| Quarter mile | 12.16 s at 195 kph |
| Top speed | 280 kph |
| 100 kph → 0 | 31.8 m, 1.22 g average |
| Max sustained lateral, 45 m radius | 1.06 g |
| Understeer gradient | +0.41 deg/g (mild understeer) |
| Yaw rise time, linear range | 96 ms, 12 % overshoot |

## Integrating into the forked engine

The binding layer needs to do four things and nothing else:

1. Implement `GroundProvider` against the engine's scene-space query, filtering
   out the querying vehicle's own bodies and mapping surface materials to
   `GroundHit::surfaceMu`.
2. Convert frames at the boundary using the rotation above.
3. Feed `DriverInput` from the input system and call `Vehicle::step()` once per
   physics tick with the tick's delta.
4. Read `Vehicle::state()` to place the visual chassis and wheel nodes, and
   `Vehicle::telemetry()` for HUD, audio and force feedback.

The core never allocates after `configure()` and holds no global state, so one
`Vehicle` per car is the whole story and they can be stepped on a job queue.
