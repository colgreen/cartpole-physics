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

The RK subclasses override the Euler base class and reuse stage arrays. [ElementwiseMath.MultiplyAdd](../src/CartPolePhysics/ElementwiseMath.cs) constructs trial states with fused multiply-add and checks for equal span lengths.

**Default timestep.** Both models default to 10 ms, using `0.01` seconds in double precision and `0.01f` in single precision. In `43f71f8` and earlier, the double-precision two-pole model rounded the default to `float` before widening it to `double`. To reproduce runs that used that default, pass `(double)0.01f`. The [WinForms sampler](../src/CartPoleWinForms/GraphSimulation.cs) already passes `0.01` explicitly.

### Sharing the derivative calculation

At `d1492e3`, the eight Heun and RK4 classes assemble the derivative in 24 places. A disposable trial put an internal `CalcDerivative(state, f, derivative)` on each of the four equations classes. It called `CalcAccelerations` and filled a supplied stage array. This kept the stage order visible in `Update` and the [paper equations](#equations-of-motion) intact. The trial also combined the two `MultiplyAdd` overloads using `T.FusedMultiplyAdd` with `IFloatingPointIeee754<T>`. Public signatures and state ownership stayed the same.

The trial passed the 13 Windows Release tests and reproduced both [analyses](experiments.md) and all six [CSVs](plots.md#reproduce-the-figures) exactly. For a separate local comparison of all 12 variants, use the [Table 4 parameters](experiments.md#common-inputs) and add a second pole of mass 0.2 kg, `r2 = 0.25` m and damping 0.004 N m s/rad where applicable. Start at `[0.125, 0.25, 0.75, 0.5]`, appending `[−0.25, −0.5]` for two poles in [state order and units](terminology.md#state). Alternate +1 and −0.75 N every 20 steps. At release and after each of 2,000 steps of 0.001 s, every state value matched the original bit for bit within each precision.

The reason to share this code is to keep the mapping from state to derivative in one place per model and precision. Local timings varied with warm-up and .NET tiered compilation. Neither implementation allocated managed memory on the measuring thread during the warmed Heun and RK4 loops (default parameters, horizontal first pole, second pole down if present, release from rest, zero force, 15,000 steps of 0.001 s per run). No consistent speed advantage was established.

### Worked checks

With the [Table 4 parameters](experiments.md#common-inputs), these local double-precision results agree with [§6.3](map.md#paper-and-review-records) to the digits shown. State arrays use the [library order and units](terminology.md#state).

- From upright rest with +1 N, one 0.01 s Euler step gave `[0, 0.00975610, 0, −0.01463415]`.
- From horizontal rest pointing right with zero force, one 0.01 s Heun step increased the angle by 0.000735 rad and gave 0.14697795 rad/s.
- To exercise both damping terms, call `CalcAccelerations` with state `[0, 0.2, π/6, 0.5]` and +1 N. The instantaneous cart and pole accelerations were +0.640609 m/s² and +6.502825 rad/s² respectively.

## What the tests establish

The [timestep tests](../src/CartPolePhysics.Tests/DoublePoleTimestepTests.cs) check both constructors that omit `tau` for double-precision two-pole Euler, Heun and RK4. Each must return the exact `double` value of `0.01` for `Tau`. From upright rest with +1 N, all six state entries after one step must match the same method with an explicit 0.01 s step.

The four [damping cases](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) cover instantaneous two-pole accelerations only. Separate [graph tests](plots.md#winforms-graph) check the sampling times, plotted variables and scales. The [worked checks](#worked-checks) and [console experiments](experiments.md) run outside xUnit.

The [12 July damping decision](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L18) allows different hinge constructions. Commit `a761c4c` introduced separate coefficients. Equal defaults would conceal a mix-up, so the tests added in `1fb8a18` use unequal coefficients and swap the complete pole inputs in both precisions.

Both poles are upright on a 1 kg cart at rest. The long pole has mass 0.1 kg, `r = 0.5` m and damping 0.001 N m s/rad. The short pole has mass 0.2 kg, `r = 0.25` m and damping 0.004 N m s/rad. Only the short pole rotates, at 1 rad/s.

Its damping moment of 0.004 N m contributes `(3/4) × 0.004 / 0.25 = 0.012` N to the cart numerator. With +1 N applied, (50) gives `(1 + 0.012) / 1.075 = 1012/1075` m/s². Equation (51) gives `−1518/1075` and `−3294/1075` rad/s² for the long and short poles. Swapping poles swaps those outputs and leaves the cart acceleration fixed. The absolute tolerances are 1e−12 for double and 1e−6 for float.

**Why a separate damping test?** In the paper’s §6.3 two-pole example the cart and both poles start at rest, so all damping terms vanish. Pole 1 is upright and pole 2 points horizontally right. With the masses, distances and force above and `g = 9.8` m/s², the local double-precision calculation gave +0.816327 m/s² for the cart and −1.224490 and +29.4 rad/s² for the poles, matching the paper.

### Independent checks for the integrators

In a disposable copy of `d1492e3`, all 13 tests still passed after replacing the last `_k4[i]` with `_k3[i]` in the [two-pole double-precision RK4 sum](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysicsRK4.cs). The timestep test compares three instances of the same method, so the mistake affected all three equally. The actual source uses the correct fourth stage.

These two local Windows Release trials use [the 7 December 2026 paper, (48)–(51) and §6.3](map.md#paper-and-review-records). Both are outside the committed suite. Use a 1 kg cart, a 0.5 kg pole with `r = 0.5` m and optionally a second of 0.25 kg with `r2 = 0.25` m. Set all damping to zero and `g = 2` m/s².

**Constant acceleration.** The poles can keep a fixed tilt when `g sin(θ) = a cos(θ)`. Set `a = g` and each pole to π/4 rad with zero angular velocity. Start the cart at 0 m moving right at 0.5 m/s. Apply total mass times `a`, hence +3 N or +3.5 N respectively.

After one 0.25 s [update](#one-update), expect 1 m/s, unchanged angles and zero angular velocities. Euler uses the initial velocity and gives 0.125 m. Heun and RK4 include `a t²/2` and give 0.1875 m. Check that the original array is retained and compare each [state component](terminology.md#state) with absolute tolerance 1e−12 for double or 1e−6 for float. All 12 combinations passed. In the altered copy only the affected case failed.

**Free motion.** To distinguish Heun from RK4, release from rest at `x = 0`, first angle π/4 rad and second angle −π/2 rad if present. Apply zero force. With no external horizontal force, the horizontal centre of mass `X = x + Σ(mᵢ rᵢ sin θᵢ) / m_tot` stays fixed in the continuous model. Evaluate `X` in double precision for both types of state. For steps of 0.125 s and 0.0625 s, take the largest absolute displacement from release in metres at the same four times (0.25, 0.5, 0.75 and 1 s).

Across both pole counts and precisions the coarse error divided by the fine error was 1.52–1.63 for Euler, 3.83–3.99 for Heun and 15.53–18.75 for RK4. The altered RK4 gave 1.87. These are local ratios rounded to two decimals, specific to the chosen steps and inputs. They illustrate the distinction between methods without setting a general acceptance threshold.
