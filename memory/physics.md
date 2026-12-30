# From applied force to the next state

## Equations of motion

[Paper §5](map.md#paper-and-review-records) assumes a cart moving horizontally at fixed height. Each slender uniform rod hinges directly on the cart at one end. The hinges can have different fixed offsets but share the cart’s acceleration. The library implements the one- and two-pole cases of the paper’s general model.

| Paper | Equations | State read by `CalcAccelerations` |
| --- | --- | --- |
| (48)–(49) | [`CartSinglePoleEquations<T>`](../src/CartPolePhysics/SinglePole/CartSinglePoleEquations.cs) | Four values from a `ReadOnlySpan<T>` |
| (50)–(51) | [`CartDoublePoleEquations<T>`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) | Six values from a `ReadOnlySpan<T>` |

`CalcAccelerations` uses one [state](terminology.md#state) and force to calculate cart acceleration first, then each angular acceleration. Cart position drops out. A local keeps the cart acceleration intact when [two outputs share a variable](code-review.md#two-outputs-sharing-a-variable).

- **Inertia.** In §4.1, `J = mr²/3` is inertia about the rod’s centre of mass, where [`r` is half the full rod length](terminology.md#inputs-and-parameters). Adding `mr²` gives `4mr²/3` about the pivot. This accounts for the factor 3/4 in the code. Commit `76210fb` replaced the earlier 7/3 and 3/7 factors.
- **Evaluation order.** Solving for cart acceleration first avoids dividing by the cosine of a pole angle, which vanishes at horizontal release. The denominator is at least the cart mass plus a quarter of the combined pole mass. [Constructors check](code-review.md#mass-and-distance-checks) for finite, positive masses and pivot distances.
- **Damping.** Linear damping is smooth through rest and can be evaluated from each trial state's velocities. With clockwise-positive angular velocity and anticlockwise-positive moments, the paper writes the opposing moment as `b_p × angular velocity`. It enters (49) and (51) with a minus sign. Each hinge also contributes to cart acceleration. Coefficients are assumed nonnegative.

The [Table 4 parameters](experiments.md#common-inputs) match the single-pole defaults. The two-pole model uses the same cart and first pole. Both hinges default to 0.001 N m s/rad.

**Why is the second pole so short?** Colin found poles of similar length harder to balance. In `0b89f69` he shortened the second rod from 0.8 m to 0.1 m and reduced its mass from 0.08 kg to 0.01 kg. Its default `r2` is therefore 0.05 m.

As in §5.1, cart mass includes any wheels and the equations neglect their rotational inertia. The library assumes the cart stays on the track. It omits the contact checks in §§3.7.1 and 3.8 and does not model collisions.

## One update

For a single pole the derivative is `[xv, xa, thetav, thetaa]`. Append the second angular velocity and acceleration for two poles. Each `Update(f)` takes the [live state span](terminology.md#state) once and advances it by one fixed `Tau` with the same force at every stage. In §6.3 a controller updating every 20 ms can take two 10 ms steps per command. Keep the command times fixed when refining the step. Replay the same commands to compare identical inputs.

| Method | Calculation from the saved state | Implementation for both precisions |
| --- | --- | --- |
| Forward Euler (RK1) | Use the current velocities for positions and current accelerations for velocities. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysics.cs) |
| Heun (RK2) | Take a full Euler trial, then advance using the mean of the initial and trial derivatives. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK2.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK2.cs) |
| Classical RK4 | Evaluate at the start, two half-step trials and a full-step trial. Weight the derivatives 1, 2, 2, 1 and divide by 6. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK4.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK4.cs) |

The RK subclasses override the Euler base class’s `Update` and reuse private stage arrays. [ElementwiseMath.MultiplyAdd](../src/CartPolePhysics/ElementwiseMath.cs) checks for equal span lengths before forming a trial state. Both models encourage [inlining `CalcAccelerations`](terminology.md#what-changed-in-the-generated-x64) into the integrators.

**Default timestep.** Both models default to 10 ms, using `0.01` seconds in double precision and `0.01f` in single precision. In `43f71f8` and earlier, the double-precision two-pole model rounded the default to `float` before widening it to `double`. To reproduce runs that used that default, pass `(double)0.01f`. The [WinForms sampler](../src/CartPoleWinForms/GraphSimulation.cs) already passes `0.01` explicitly.

### Sharing the derivative calculation

The Heun and RK4 implementations call the equations class’s internal `CalcDerivative` once per stage. It evaluates [the accelerations](#equations-of-motion) and fills a supplied derivative array in state order. This keeps one mapping per model. Euler uses the accelerations directly so it needs no stage array. The [trial-state helper](../src/CartPolePhysics/ElementwiseMath.cs) is a generic method on the non-generic `ElementwiseMath` class. It uses `T.FusedMultiplyAdd` just as Euler does.

For a local comparison with `57be734` across all 12 variants of [equations (48)–(51) and the §6.3 methods](map.md#paper-and-review-records), use the [Table 4 parameters](experiments.md#common-inputs) and add a second pole of mass 0.2 kg, `r2 = 0.25` m and damping 0.004 N m s/rad where applicable. Start at `[0.125, 0.25, 0.75, 0.5]`, appending `[−0.25, −0.5]` for two poles in [state order and units](terminology.md#state). Alternate +1 and −0.75 N every 20 steps. At release and after each of 2,000 steps of 0.001 s, every state value matched the original bit for bit within each precision. Each integrator kept the caller’s array.

**Allocation check.** On Windows x64 with .NET 10.0.16 in Release, `GC.GetAllocatedBytesForCurrentThread()` showed no managed allocation during any of the 12 update loops. Use default parameters, the first pole horizontal to the right, the second down if present, release from rest, zero force and 15,000 steps of 0.001 s. Warm up each instance with one run, reset the array and measure the next run. The timing trials at `d1492e3` varied with warm-up and .NET tiered compilation. They established no consistent speed advantage for sharing the derivative calculation.

### Generic maths for float and double

Since `a3cf0a2` the [eight public types](../README.md#cartpolephysics) use `where T : IFloatingPointIeee754<T>`. Separate one- and two-pole equations simplify comparison with [paper §5](#equations-of-motion). One class per model and method keeps stage order explicit. Both precisions share `T.SinCos` and [`T.FusedMultiplyAdd`](https://learn.microsoft.com/en-us/dotnet/api/system.numerics.ifloatingpointieee754-1.fusedmultiplyadd?view=net-10.0). The [console recorders](plots.md#console-sampling-options) also use generic maths.

**Sine and cosine.** Both [equations classes](#equations-of-motion) call `T.SinCos` once per pole angle in radians. This keeps each pair together without changing the order of the arithmetic that follows. Earlier local timings showed no consistent speed advantage. On Windows x64 with .NET 10.0.16 in Release, all 12 [state traces](#sharing-the-derivative-calculation) matched those from `0c0fa46` bit for bit. That version used separate `T.Sin` and `T.Cos` calls. Both [console reports](experiments.md) and all six [CSV files](plots.md#reproduce-the-figures) were unchanged.

**Conversion convention.** Use local declarations such as `T three = T.CreateChecked(3);`, `T four = T.CreateChecked(4);` and `T threeQuarters = three / four;`. Keep the standard [generic maths](https://learn.microsoft.com/en-us/dotnet/standard/generics/math) spelling and avoid a custom `Num` helper.

**Cost of local constants.** On Windows x64 with .NET 10.0.16 in Release, `DOTNET_JitDisasm=CalcAccelerations` and `DOTNET_TieredCompilation=0` showed 3, 4 and 0.75 directly in the optimised code for both pole counts and precisions. There were no calls to `CreateChecked` in these four methods. An earlier trial with tiering enabled did see calls in the initial Tier 0 code. The warmed Tier 1 single-pole code used the same constants as a version with `static readonly T` fields. Register choices and instruction order differed. Three timing runs showed no consistent advantage for fields. A separate trial at `57be734` found that `MultiplyAdd<T>` compiled to the same instructions as the two original overloads with tiering off.

Precomputing `three / (four * r)` in the constructor removed one division per call in a single-pole prototype because `r` is fixed per instance. The prototype with static fields and the precomputed coefficient passed all 13 original tests and reproduced the [state comparison above](#sharing-the-derivative-calculation), both analyses and all six CSVs exactly. With the [§6.3 damping inputs](#worked-checks) and `r` varied across 0.5, 0.25, 0.3 and 0.05 m, both instantaneous accelerations matched the original bit for bit in each precision. The library keeps the coefficient visible in the equations.

The argument is evaluated before conversion. `T.CreateChecked(3 / 4)` converts integer zero. Likewise `T.CreateChecked(0.01f)` carries float rounding into the [double timestep](#one-update).

### Worked checks

With the [Table 4 parameters](experiments.md#common-inputs), these local double-precision results agree with [§6.3](map.md#paper-and-review-records) to the digits shown. State arrays use the [library order and units](terminology.md#state).

- From upright rest with +1 N, one 0.01 s Euler step gave `[0, 0.00975610, 0, −0.01463415]`.
- From horizontal rest pointing right with zero force, one 0.01 s Heun step increased the angle by 0.000735 rad and gave 0.14697795 rad/s.
- To exercise both damping terms, call `CalcAccelerations` with state `[0, 0.2, π/6, 0.5]` and +1 N. The instantaneous cart and pole accelerations were +0.640609 m/s² and +6.502825 rad/s² respectively.

## What the tests establish

The [state tests](../src/CartPolePhysics.Tests/StateTests.cs) check lengths, null equations, edits to adjacent slices and accelerations at a nonzero offset. In the [slice test](../src/CartPolePhysics.Tests/IntegratorTests.cs) set the cart velocity to 1 m/s after construction. From upright with no damping or force, only position changes in 0.25 s, from 0 to 0.25 m. Check the entire buffer exactly, including both neighbours.

The [timestep tests](../src/CartPolePhysics.Tests/DoublePoleTimestepTests.cs) check both constructors that omit `tau` for double-precision two-pole Euler, Heun and RK4. Each must return the exact `double` value of `0.01` for `Tau`. From upright rest with +1 N, all six state entries after one step must match the same method with an explicit 0.01 s step.

The [single-pole damping tests](../src/CartPolePhysics.Tests/SinglePoleDampingTests.cs) use the [§6.3 example above](#worked-checks) with the default parameters and a read-only span. The paper gives six decimal places. The absolute tolerances for both accelerations are 5 × 10⁻⁷ for `double` and 10⁻⁶ for `float`. The [two-pole tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) cover unequal hinge coefficients, [default damping with opposite pole directions](review-91ab1c4.md#two-pole-damping-tests) and [cart drag](code-review.md#two-pole-cart-drag).

The [integrator tests](#independent-checks-for-the-integrators) check constant acceleration, horizontal centre of mass and [energy conservation](experiments.md#energy-conservation-without-damping). The [Table 5 tests](experiments.md#table-5) check the passing and failing step counts for each method. Separate [graph tests](plots.md#winforms-graph) check sampling times, plotted variables and scales. Run the other worked examples and the [full console experiments](experiments.md) outside xUnit.

The [12 July damping decision](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L18) allows different hinge constructions. Commit `a761c4c` introduced separate coefficients. Equal defaults would conceal a mix-up, so the tests added in `1fb8a18` use unequal coefficients and swap the complete pole inputs in both precisions.

Both poles are upright on a 1 kg cart at rest. The long pole has mass 0.1 kg, `r = 0.5` m and damping 0.001 N m s/rad. The short pole has mass 0.2 kg, `r = 0.25` m and damping 0.004 N m s/rad. Only the short pole rotates, at 1 rad/s.

Its damping moment of 0.004 N m contributes `(3/4) × 0.004 / 0.25 = 0.012` N to the cart numerator. With +1 N applied, (50) gives `(1 + 0.012) / 1.075 = 1012/1075` m/s². Equation (51) gives `−1518/1075` and `−3294/1075` rad/s² for the long and short poles. Swapping poles swaps those outputs and leaves the cart acceleration fixed. The absolute tolerances are 1e−12 for double and 1e−6 for float.

**Why a separate damping test?** In the paper’s §6.3 two-pole example the cart and both poles start at rest, so all damping terms vanish. Pole 1 is upright and pole 2 points horizontally right. With the masses, distances and force above and `g = 9.8` m/s², the local double-precision calculation gave +0.816327 m/s² for the cart and −1.224490 and +29.4 rad/s² for the poles, matching the paper.

### Independent checks for the integrators

In a disposable copy of `d1492e3`, all 13 tests still passed after replacing the last `_k4[i]` with `_k3[i]` in the two-pole double-precision RK4 sum. The timestep test compares three instances of the same method, so the mistake affected all three equally. The [generic implementation](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK4.cs) uses the correct fourth stage.

The [integrator tests](../src/CartPolePhysics.Tests/IntegratorTests.cs) exercise both pole counts, both precisions and all three methods. They use two local scenarios based on [the 7 December 2026 paper, (48)–(51) and §§6.2–6.3](map.md#paper-and-review-records). Use a 1 kg cart, a 0.5 kg pole with `r = 0.5` m and optionally a second of 0.25 kg with `r2 = 0.25` m. Set all damping to zero and `g = 2` m/s². Against the unmodified library at `57be734` the original 24 constant-acceleration and centre-of-mass cases passed. Repeating the deliberate RK4 mistake in a disposable copy failed just the two affected cases.

**Constant acceleration.** The poles can keep a fixed tilt when `g sin(θ) = a cos(θ)`. Set `a = g` and each pole to π/4 rad with zero angular velocity. Start the cart at 0 m moving right at 0.5 m/s. Apply total mass times `a`, hence +3 N or +3.5 N respectively.

After one 0.25 s [update](#one-update), expect 1 m/s, unchanged angles and zero angular velocities. Euler uses the initial velocity and gives 0.125 m. Heun and RK4 include `a t²/2` and give 0.1875 m. Check that `State` exposes the caller’s storage and compare each [component](terminology.md#state) with absolute tolerance 1e−12 for double or 1e−6 for float. All 12 combinations passed. In the altered copy only the affected case failed.

**Free motion.** To distinguish Heun from RK4, release from rest at `x = 0`, first angle π/4 rad and second angle −π/2 rad if present. Apply zero force. With no external horizontal force, the horizontal centre of mass `X = x + Σ(mᵢ rᵢ sin θᵢ) / m_tot` stays fixed in the continuous model. Evaluate `X` in double precision for both types of state. For steps of 0.125 s and 0.0625 s, take the largest absolute displacement from release in metres at the same four times (0.25, 0.5, 0.75 and 1 s).

Across both pole counts and precisions the coarse error divided by the fine error was 1.52–1.63 for Euler, 3.83–3.99 for Heun and 15.53–18.75 for RK4. The altered RK4 gave 1.87. These are local ratios rounded to two decimals. The test allows ratios of 1.2–2.5, 3–6 and 8–32 respectively and limits fine-step drift to 0.025, 0.002 and 0.000001 m. These bounds are specific to the chosen steps and inputs.

The [12 energy cases](experiments.md#energy-conservation-without-damping) use the same free motion and sample times. They check total mechanical energy in joules, which also tests the rods’ rotational inertia.
