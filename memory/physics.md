# From applied force to the next state

## Equations of motion

[Paper §5](map.md#paper-and-review-records) assumes a cart moving horizontally at fixed height. Each slender uniform rod hinges directly on the cart at one end. The hinges can have different fixed offsets but share the cart’s acceleration. The library implements the one- and two-pole cases of the paper’s general model.

| Paper | Double precision | Single precision |
| --- | --- | --- |
| (48)–(49) | [CartSinglePoleEquations](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePoleEquations.cs) takes `Span<double>` | [CartSinglePoleEquations](../src/CartPolePhysics/SinglePole/SinglePrecision/CartSinglePoleEquations.cs) takes `float[]` |
| (50)–(51) | [CartDoublePoleEquations](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePoleEquations.cs) takes `double[]` | [CartDoublePoleEquations](../src/CartPolePhysics/DoublePole/SinglePrecision/CartDoublePoleEquations.cs) takes `float[]` |

Each `CalcAccelerations` reads one [state](terminology.md#state) and force. It computes the cart acceleration first, then uses it for each angular acceleration before any state changes. Cart position is integrated even though its absolute value drops out of the accelerations.

- **Inertia.** In §4.1, `J = mr²/3` is inertia about the rod’s centre of mass, where [`r` is half the full rod length](terminology.md#inputs-and-parameters). Adding `mr²` gives `4mr²/3` about the pivot. This accounts for the factor 3/4 in the code. Commit `76210fb` replaced the earlier 7/3 and 3/7 factors.
- **Evaluation order.** Solving for cart acceleration first avoids dividing by the cosine of a pole angle, which vanishes at horizontal release. For positive masses the denominator is at least the cart mass plus one quarter of the combined pole mass. Each pole also needs a positive `r`. Constructors accept parameters without enforcing the paper’s physical domain.
- **Damping.** Linear damping is smooth through rest and can be evaluated from each trial state's velocities. With clockwise-positive angular velocity and anticlockwise-positive moments, the paper writes the opposing moment as `b_p × angular velocity`. It enters (49) and (51) with a minus sign. Each hinge also contributes to cart acceleration. Coefficients are assumed nonnegative.

The [Table 4 parameters](experiments.md#common-inputs) match the single-pole defaults. The two-pole model uses the same cart and first pole. Both hinges default to 0.001 N m s/rad.

**Why is the second pole so short?** Colin found poles of similar length harder to balance. In `0b89f69` he shortened the second rod from 0.8 m to 0.1 m and reduced its mass from 0.08 kg to 0.01 kg. Its default `r2` is therefore 0.05 m.

As in §5.1, cart mass includes any wheels and the equations neglect their rotational inertia. The library assumes the cart stays on the track. It omits the contact checks in §§3.7.1 and 3.8 and does not model collisions.

## One update

For a single pole the derivative is `[xv, xa, thetav, thetaa]`. Append the second angular velocity and acceleration for two poles. Each `Update(f)` advances the live array by one fixed `Tau` with the same force at every stage. In §6.3 a controller updating every 20 ms can take two 10 ms steps per command. Keep the command times fixed when refining the step. Replay the same commands to compare identical inputs.

| Method | Calculation from the saved state | Double-precision examples |
| --- | --- | --- |
| Forward Euler (RK1) | Use the current velocities for positions and current accelerations for velocities. | [One pole](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysics.cs), [two poles](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysics.cs) |
| Heun (RK2) | Take a full Euler trial, then advance using the mean of the initial and trial derivatives. | [One pole](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysicsRK2.cs), [two poles](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysicsRK2.cs) |
| Classical RK4 | Evaluate at the start, two half-step trials and a full-step trial. Weight the derivatives 1, 2, 2, 1 and divide by 6. | [One pole](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysicsRK4.cs), [two poles](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysicsRK4.cs) |

The RK subclasses override the Euler base class and reuse stage arrays. [ElementwiseMath.MultiplyAdd](../src/CartPolePhysics/ElementwiseMath.cs) constructs trial states with fused multiply-add and checks for equal span lengths. The nominal default step is 0.01 s. The double-precision two-pole base initialises it from the float literal `0.01f`. Pass the step explicitly for comparisons.

### Worked checks

With the [Table 4 parameters](experiments.md#common-inputs), these local double-precision results agree with [§6.3](map.md#paper-and-review-records) to the digits shown. State arrays use the [library order and units](terminology.md#state).

- From upright rest with +1 N, one 0.01 s Euler step gave `[0, 0.00975610, 0, −0.01463415]`.
- From horizontal rest pointing right with zero force, one 0.01 s Heun step increased the angle by 0.000735 rad and gave 0.14697795 rad/s.
- To exercise both damping terms, call `CalcAccelerations` with state `[0, 0.2, π/6, 0.5]` and +1 N. The instantaneous cart and pole accelerations were +0.640609 m/s² and +6.502825 rad/s² respectively.

## What the tests establish

The four [damping cases](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) cover instantaneous two-pole accelerations only. Separate [graph tests](plots.md#winforms-graph) check the sampling times, plotted variables and scales. The [worked checks](#worked-checks) and [console experiments](experiments.md) run outside xUnit.

The [12 July damping decision](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L18) allows different hinge constructions. Commit `a761c4c` introduced separate coefficients. Equal defaults would conceal a mix-up, so the tests added in `1fb8a18` use unequal coefficients and swap the complete pole inputs in both precisions.

Both poles are upright on a 1 kg cart at rest. The long pole has mass 0.1 kg, `r = 0.5` m and damping 0.001 N m s/rad. The short pole has mass 0.2 kg, `r = 0.25` m and damping 0.004 N m s/rad. Only the short pole rotates, at 1 rad/s.

Its damping moment of 0.004 N m contributes `(3/4) × 0.004 / 0.25 = 0.012` N to the cart numerator. With +1 N applied, (50) gives `(1 + 0.012) / 1.075 = 1012/1075` m/s². Equation (51) gives `−1518/1075` and `−3294/1075` rad/s² for the long and short poles. Swapping poles swaps those outputs and leaves the cart acceleration fixed. The absolute tolerances are 1e−12 for double and 1e−6 for float.

**Why a separate damping test?** In the paper’s §6.3 two-pole example the cart and both poles start at rest, so all damping terms vanish. Pole 1 is upright and pole 2 points horizontally right. With the masses, distances and force above and `g = 9.8` m/s², the local double-precision calculation gave +0.816327 m/s² for the cart and −1.224490 and +29.4 rad/s² for the poles, matching the paper.
