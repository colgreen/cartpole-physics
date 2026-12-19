# Terminology and units

## Pole count and precision

The first name under [CartPolePhysics](../src/CartPolePhysics/) selects the model. The second selects the arithmetic. For example, `DoublePole.SinglePrecision` means two poles using `float`. `SinglePole.DoublePrecision` means one pole using `double`. Each combination has its own equations and Euler, RK2 and RK4 classes.

The [README overview](../README.md#source-code-overview) calls the folders `Double` and `Single` and describes exact mirrors. Use the [actual paths and signatures](physics.md#equations-of-motion) when porting code. For instance, only the double-precision single-pole `CalcAccelerations` takes a span.

## State

The [one-pole array](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysics.cs) has four entries. The [two-pole array](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysics.cs) appends a second angle and angular velocity. Each pole pivots directly on the cart. Both angles are measured from upright.

| Index | Quantity | Unit and positive direction |
| --- | --- | --- |
| 0 | Cart position `x` | m, right |
| 1 | Cart velocity `xv` | m/s, right |
| 2, 4 | Pole angle `theta`, `theta2` | rad, clockwise |
| 3, 5 | Angular velocity `thetav`, `thetav2` | rad/s, clockwise |

An angle of 0 is upright, π/2 points right and π points down. **Unwrapped** means that a full turn changes the recorded angle by 2π. This matters when subtracting two angles in [Table 5](experiments.md#table-5).

Both double-pole `State` property comments list only indices 0–3. The backing fields, constructors, update loops and [tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) use six, including in [single precision](../src/CartPolePhysics/DoublePole/SinglePrecision/CartDoublePolePhysics.cs). The state-taking constructors keep the supplied array and `State` returns it. Copy it to preserve an earlier state or start an independent run. Length checks in those constructors use `Debug.Assert`.

## Inputs and parameters

The units and signs come from the [paper, Tables 2–3](map.md#paper-and-review-records).

- `Tau` (τ) is seconds per integration step. `Update(f)` takes a horizontal force in newtons, positive right. `g` is the positive magnitude of gravitational acceleration in m/s².
- `m_c` is the cart mass in kg, including any wheels. `m` and `m2` are pole masses in kg. The paper's total mass `m_tot` is `m_t` for one pole and `m_sigma` for two.
- `r` and `r2` are distances in metres from hinge to centre of mass. For an end-hinged uniform rod of full length `L`, pass `L/2`. A positional caller carried over from before commit `894826e` can still compile while passing a full length to the single-pole constructor. That would double the intended distance.
- `b_c` (N s/m) relates cart velocity to opposing force. `b_p` or `b_p1` and `b_p2` (N m s/rad) relate angular velocity to the moment opposing rotation at each hinge. These coefficients describe linear damping. The paper discusses other friction laws separately.
- `xa` is cart acceleration in m/s². `thetaa` or `thetaa1` and `thetaa2` are angular accelerations in rad/s². They enter the [derivative used by the integrator](physics.md#one-update).
