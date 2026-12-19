# Rigid-body simulator: a tumbling die, a 3R arm and a four-bar linkage

**Three-dimensional rigid-body dynamics in MATLAB, from Newton's and Euler's equations up:
a thrown die that lands on a face nobody chose, a planar three-link manipulator with
recursive Newton–Euler dynamics and four controllers, and a four-bar linkage solved through
its loop-closure constraint — with an interactive lab app, diagnostic dashboards and 118
tests that check the physics against closed-form answers and conservation laws.**

[![CI](https://github.com/Samarth030312/rigid-body-simulator/actions/workflows/ci.yml/badge.svg)](https://github.com/Samarth030312/rigid-body-simulator/actions/workflows/ci.yml)
![MATLAB](https://img.shields.io/badge/MATLAB-R2021b%2B-orange)
![Toolboxes](https://img.shields.io/badge/toolboxes-none-success)
![Platforms](https://img.shields.io/badge/runs%20on-Windows%20%C2%B7%20macOS%20%C2%B7%20Linux-blue)
![License](https://img.shields.io/badge/license-MIT-green)

<p align="center">
  <img src="docs/img/app.png" width="880"
       alt="The lab app: parameter boxes on the left, a 16 mm die mid-bounce above a floor in the centre with its body axes drawn, and four plots on the right showing height, energy, speed and angular speed against time.">
  <br><sub>A 16 mm die, thrown at 0.4 m/s with 33 rad/s of spin. The face it shows at the end
  is read from the simulated orientation; nothing about the outcome is prescribed.</sub>
</p>

Three mechanisms, one core. The same rotation matrices, inertia tensors and Newton–Euler
routines serve all three models, so a sign convention is written once and tested once.

## Get it running

MATLAB R2021b or newer, on Windows, macOS or Linux. **No toolbox is required** — base
MATLAB only, nothing to install, nothing to compile.

```matlab
gitclone("https://github.com/Samarth030312/rigid-body-simulator.git", Depth=1); cd rigid-body-simulator; setup open
```

That puts the repository on the path, checks the computer and opens the lab app. Then,
step by step: **[replicate](docs/REPLICATE.md)**.

Without the app:

```matlab
setup
res = rbsim.dice.simulate(rbsim.dice.defaults());   res.summary
rigid_body_examples      % the reference numbers below
setup test               % 118 tests, about two minutes
```

## What it shows

Reproduce any of these with `rigid_body_examples`; the full account is in
**[results](docs/RESULTS.md)**.

- **Free flight is exact, not approximately exact.** With the floor switched off, the die's
  trajectory is the analytic parabola and its orientation the closed-form fixed-axis
  rotation. Over 0.3 s the energy moves by 6×10⁻¹⁷ J and the angular momentum by 4×10⁻²⁰ —
  rounding, not physics.
- **The outcome of a throw is produced, not chosen.** The uppermost face is read from the
  final rotation matrix. Eight throws differing only in initial spin settle on at least
  three different faces; every one lands flat to better than 0.01°; repeating a throw
  repeats the face, and halving the time step does not change it.
- **The recursive manipulator dynamics reduce to the textbook case.** Give the third link
  no mass and the three-link inverse dynamics reproduces the standard closed-form planar
  two-link equations to 10⁻¹¹ N·m, term for term.
- **Energy is a measurement here, not a slogan.** The undamped arm holds 28 J to within
  9×10⁻⁶ J over two seconds; with damping, the energy lost equals the damper work to
  7×10⁻⁹ J, because the work is integrated alongside the state rather than summed afterwards.
- **The linkage stays closed.** Driven through full turns, the largest residual of the
  loop-closure equations is 8×10⁻¹⁶ m, and it does not grow with time: position is solved
  from the constraint at every sample instead of being integrated.
- **The dynamics are checked against a second, independent derivation.** The four-bar's
  crank acceleration from nine free-body equations agrees with a one-degree-of-freedom
  energy equation to 10⁻⁶, and that route also yields the joint reaction forces — 15.9 N
  peak at the crank bearing for the shipped geometry.

## The three models

| | Kinematics | Dynamics | Drawn |
|---|---|---|---|
| **Die** | orientation as a rotation matrix; rotations about body-fixed or space-fixed axes in any of the twelve triples; both angular-velocity forms | Newton in the world frame, Euler about the centre of mass in the body frame, cube inertia, gravity; optional penalty contact with the floor | cube with pips, body frame, trajectory, velocity and spin arrows |
| **3R arm** | frame composition; velocity and acceleration propagated link by link to the tool | recursive Newton–Euler inverse dynamics; mass matrix assembled from it for forward dynamics; free, constant-torque, PD and computed-torque control | links, joints, centres of mass, link frames, tool path |
| **Four-bar** | loop closure in Freudenstein's form, solved in closed form with an explicit assembly branch; velocities and accelerations from the differentiated constraint; Grashof classification; toggle detection | per-link free-body Newton–Euler giving the crank acceleration or the required torque, and every joint reaction | ground, crank, coupler, rocker, coupler-point curve |

Each returns the same result struct, which is why one app and one dashboard serve all three.

## How it is kept honest

Four kinds of evidence, in order of preference: a **closed-form answer** (the projectile,
the freely precessing symmetric top, a rotation matrix for known angles); a **conservation
law** (energy and angular momentum, or the work done when they should change); an
**independent second derivation** (the linkage's energy equation against its free-body
solution, the arm's mass matrix against a link-by-link kinetic energy, the inertia formulas
against a direct discretisation of the defining integral); and **finite differences** for
every claimed velocity or acceleration relation. Details in
**[validation](docs/validation/VALIDATION.md)**.

The mechanics never reaches up into the app or the drawing code — a test enforces it by
inspecting the source — so every model runs head-less and is testable on its own.

## Documentation

| | |
|---|---|
| [First principles](docs/FIRST_PRINCIPLES.md) | what is computed, in the order it is computed, and the check on each step |
| [How it works](docs/HOW_IT_WORKS.md) | the pipeline from a parameter struct to a drawn scene |
| [Replicate](docs/REPLICATE.md) | run it, check it, change it, regenerate the figures |
| [Results](docs/RESULTS.md) | what the three models show |
| [Conventions](docs/architecture/CONVENTIONS.md) | frames, rotation order, units, state layouts — frozen |
| [Code layout](docs/architecture/MATLAB.md) | packages, layering, the result struct, naming |
| [Decisions](docs/knowledge-base/ENGINEERING_DECISIONS.md) | numbered, with the alternatives rejected |
| [References](docs/knowledge-base/REFERENCES.md) | the standard works the mechanics comes from |
| [Open items](docs/knowledge-base/OPEN_ITEMS.md) | known limitations |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | every error the code raises, and its fix |

## Layout

```
setup.m                      path, checks, app, tests — the only entry point
matlab/functions/+rbsim/     math · body · solver · dice · robot · fourbar · viz
matlab/apps/rigid_body_lab/  the lab app
matlab/scripts/              worked examples, playground, figure generation
matlab/tests/                118 tests, matlab.unittest
docs/                        the pages above
scripts/validation/          repository hygiene, also run in CI
```

## Who it's for

Anyone learning three-dimensional rigid-body dynamics hands-on and wanting to check the
result against physics rather than take it on faith:

- **Mechanical engineers** — inertia tensors, Newton–Euler equations, mechanism kinematics,
  and the joint reaction forces on a four-bar linkage.
- **Robotics students** — recursive Newton–Euler inverse dynamics for a planar 3R manipulator,
  the mass matrix for forward dynamics, and free / constant-torque / PD / computed-torque control.
- **Controls and CS engineers** — a tested simulation core (118 tests against closed-form
  answers and conservation laws) with no toolbox dependency, head-less and scriptable.

## Related labs

Part of a series of first-principles control and mechatronics labs — each one builds the rig
or model, writes the control, identifies the plant, and measures how far the model was off:

- [steval-edukit](https://github.com/Samarth030312/steval-edukit) — STM32F401RE rotary inverted pendulum (Furuta): energy swing-up, LQR and PID
- [rhino-rmcs-2303-dc-servo-control](https://github.com/Samarth030312/rhino-rmcs-2303-dc-servo-control) — Rhino RMCS-2303 DC servo over Modbus: speed and position control
- [arduino-temperature-control-lab](https://github.com/Samarth030312/arduino-temperature-control-lab) — thermal process control, on-off through PID
- [arduino-water-level-control-lab](https://github.com/Samarth030312/arduino-water-level-control-lab) — tank level control with ultrasonic sensing
- [pneumatic-circuits-openmodelica](https://github.com/Samarth030312/pneumatic-circuits-openmodelica) — ISO 6358 pneumatic circuits in OpenModelica

## Licence

MIT — see [LICENSE](LICENSE). No third-party code is vendored; see
[THIRD_PARTY.md](THIRD_PARTY.md).
