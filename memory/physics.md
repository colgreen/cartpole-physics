# From applied force to the next state

## Equations of motion

[§5 of the 7 December 2026 paper](map.md#paper-and-review-records) assumes a cart moving horizontally at fixed height. Each slender uniform rod hinges directly on the cart at one end. The hinges can have different fixed offsets but share the cart’s acceleration.

| Paper | Equations | State read by `CalcAccelerations` |
| --- | --- | --- |
| (48)–(49) | [`CartSinglePoleEquations<T>`](../src/CartPolePhysics/SinglePole/CartSinglePoleEquations.cs) | Four values from a `ReadOnlySpan<T>` |
| (50)–(51) | [`CartDoublePoleEquations<T>`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) | Six values from a `ReadOnlySpan<T>` |

`CalcAccelerations` uses one [state](terminology.md#state) and force to calculate cart acceleration first, then each angular acceleration. Cart position drops out. A local keeps the cart acceleration intact when [two outputs share a variable](code-review.md#two-outputs-sharing-a-variable).

- **Inertia.** In §4.1, `J = mr²/3` is inertia about the rod’s centre of mass, where [`r` is half the full rod length](terminology.md#inputs-and-parameters). Adding `mr²` gives `4mr²/3` about the pivot. This accounts for the factor 3/4 in the code. Commit `76210fb` replaced the earlier 7/3 and 3/7 factors.
- **Evaluation order.** Solving for cart acceleration first avoids dividing by the cosine of a pole angle, which vanishes at horizontal release. The denominator is at least the cart mass plus a quarter of the combined pole mass. [Constructors check](code-review.md#mass-and-distance-checks) for finite, positive masses and pivot distances.
- **Damping.** Linear damping is smooth through rest and can be evaluated from each trial state's velocities. With clockwise-positive angular velocity and anticlockwise-positive moments, the paper writes the opposing moment as `b_p × angular velocity`. It enters (49) and (51) with a minus sign. Each hinge also contributes to cart acceleration. Coefficients are assumed nonnegative.

**Defaults.** Both models use the [Table 4 physical parameters](experiments.md#common-inputs) for the cart and first pole. Both hinges use 0.001 N m s/rad. Colin found poles of similar length harder to balance, so in `0b89f69` he shortened the second rod from 0.8 to 0.1 m (`r2 = 0.05` m) and reduced its mass from 0.08 to 0.01 kg.

As in §5.1, cart mass includes any wheels and the equations neglect their rotational inertia. The library assumes the cart stays on the track. It omits the contact checks in §§3.7.1 and 3.8 and does not model collisions.

## One update

For a single pole the derivative is `[xv, xa, thetav, thetaa]`. Append the second angular velocity and acceleration for two poles. Each `Update(f)` takes the [live state span](terminology.md#state) once and advances it by one fixed `Tau`.

**Force timing.** The library implements the held-command case of §6.3. Every stage, including the endpoint trial, uses the same force. A new command first applies on the next call. To compare timesteps with identical inputs, replay the same commands at the same times. For a 20 ms controller interval, use each force for two 10 ms steps when halving the step.

| Method | Calculation from the saved state | Implementation for both precisions |
| --- | --- | --- |
| Forward Euler (RK1) | Use the current velocities for positions and current accelerations for velocities. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysics.cs) |
| Heun (RK2) | Take a full Euler trial, then advance using the mean of the initial and trial derivatives. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK2.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK2.cs) |
| Classical RK4 | Evaluate at the start, two half-step trials and a full-step trial. Weight the derivatives 1, 2, 2, 1 and divide by 6. | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK4.cs), [two poles](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK4.cs) |

The RK subclasses override `Update` and reuse private stage arrays. Both models encourage [inlining `CalcAccelerations`](terminology.md#what-changed-in-the-generated-x64).

**Default timestep.** Both models default to 10 ms, using `0.01` seconds in double precision and `0.01f` in single precision. In `43f71f8` and earlier, the double-precision two-pole model rounded the default to `float` before widening it to `double`. To reproduce runs that used that default, pass `(double)0.01f`. The [WinForms sampler](../src/CartPoleWinForms/GraphSimulation.cs) already passes `0.01` explicitly.

### Sharing the derivative calculation

Heun and RK4 call `CalcDerivative` once per stage. It fills the derivative array in state order, keeping one mapping per model. Euler uses the accelerations directly. [`ElementwiseMath.MultiplyAdd<T>`](../src/CartPolePhysics/ElementwiseMath.cs) checks for equal span lengths and forms trial states with `T.FusedMultiplyAdd`.

#### Alternating force check

Several [independent checks](verification.md#physics-checks-outside-the-test-suite) reuse these inputs for [§5 (48)–(51) and §6.3](map.md#paper-and-review-records).

- Use the [Table 4 physical parameters](experiments.md#common-inputs). For two poles add a 0.2 kg rod with `r2 = 0.25` m and damping 0.004 N m s/rad.
- Start at `[0.125, 0.25, 0.75, 0.5]`, appending `[−0.25, −0.5]` for two poles in [state order and units](terminology.md#state).
- Run 2,000 steps of 0.001 s. Apply +1 N for the first 20 steps, then −0.75 N for 20 steps. Repeat this cycle through 2 s.

Comparing [`a3cf0a2` with `57be734`](map.md#earlier-commit-references), all 12 combinations of pole count, method and precision kept the caller’s array and matched the original state bit for bit at release and every step end.

#### Allocation check

With the [zero-force inputs](terminology.md#zero-force-comparison), warm up each instance for 15,000 steps, reset the array and measure the next run. On Windows x64 with .NET 10.0.16 in Release, `GC.GetAllocatedBytesForCurrentThread()` showed no managed allocation during any of the 12 update loops. Timings at `d1492e3` varied with warm-up and .NET tiered compilation. They showed no consistent speed advantage for sharing the derivative calculation.

### Generic maths for float and double

Since `a3cf0a2` the [eight public types](../README.md#cartpolephysics) use `where T : IFloatingPointIeee754<T>`. Separate equations for each model follow [§5](#equations-of-motion). Each integrator keeps its stage order explicit. Both precisions share the same [fused multiply-add](https://learn.microsoft.com/en-us/dotnet/api/system.numerics.ifloatingpointieee754-1.fusedmultiplyadd?view=net-10.0) calls. The [console recorders](plots.md#console-sampling-options) also use generic maths.

**Constants.** Use standard [generic maths](https://learn.microsoft.com/en-us/dotnet/standard/generics/math) in place of a custom `Num` helper. Convert before dividing.

```csharp
T three = T.CreateChecked(3);
T four = T.CreateChecked(4);
T threeQuarters = three / four;
```

`T.CreateChecked(3 / 4)` converts integer zero. Likewise `T.CreateChecked(0.01f)` carries float rounding into the [double timestep](#one-update).

**Local checks.** On Windows x64 with .NET 10.0.16 in Release, the generic implementation reproduced both [console reports](experiments.md) from `57be734` in full.

- **Sine and cosine.** Each model calls `T.SinCos` once per angle in radians. Replacing the separate calls in `0c0fa46` preserved the order of subsequent operations. All 12 [state traces](#alternating-force-check) matched bit for bit. Both [console reports](experiments.md) and all six [CSVs](plots.md#reproduce-the-figures) were unchanged. Earlier timings showed no consistent speed advantage.
- **Generated code.** With `DOTNET_JitDisasm=CalcAccelerations` and `DOTNET_TieredCompilation=0`, both models and precisions used 3, 4 and 0.75 directly. With tiering enabled, Tier 0 called `CreateChecked`. Warmed Tier 1 single-pole code used the same constants as `static readonly T` fields, with different registers and instruction order. Three timing runs showed no consistent advantage for fields. In a separate trial at `57be734`, `MultiplyAdd<T>` matched the original overloads instruction for instruction with tiering off.
- **Precomputation.** A single-pole prototype used static fields and computed `three / (four * r)` once in the constructor, saving one division per call. It passed the 13 original tests and reproduced the traces, reports and CSVs exactly. With the [§6.3 damping inputs](#worked-checks) at `r` = 0.5, 0.25, 0.3 and 0.05 m, both instantaneous accelerations matched bit for bit in each precision. The library keeps the coefficient visible in the equations.

## Worked checks

With the [Table 4 parameters](experiments.md#common-inputs), these local double-precision results agree with [§6.3](map.md#paper-and-review-records) to the digits shown. State arrays use the [library order and units](terminology.md#state).

- From upright rest with +1 N, one 0.01 s Euler step gave `[0, 0.00975610, 0, −0.01463415]`.
- From horizontal rest pointing right with zero force, one 0.01 s Heun step increased the angle by 0.000735 rad and gave 0.14697795 rad/s.
- To exercise both damping terms, call `CalcAccelerations` with state `[0, 0.2, π/6, 0.5]` and +1 N. The instantaneous cart and pole accelerations were +0.640609 m/s² and +6.502825 rad/s² respectively.

## What the tests establish

The [state tests](../src/CartPolePhysics.Tests/StateTests.cs) check lengths, null equations, edits to adjacent slices and accelerations at a nonzero offset. In the [slice test](../src/CartPolePhysics.Tests/IntegratorTests.cs) set the cart velocity to 1 m/s after construction. From upright with no damping or force, only position changes in 0.25 s, from 0 to 0.25 m. Check the entire buffer exactly, including both neighbours.

The [timestep tests](../src/CartPolePhysics.Tests/DoublePoleTimestepTests.cs) check both constructors that omit `tau` for double-precision two-pole Euler, Heun and RK4. Each must return the exact `double` value of `0.01` for `Tau`. From upright rest with +1 N, all six state entries after one step must match the same method with an explicit 0.01 s step.

The [single-pole damping tests](../src/CartPolePhysics.Tests/SinglePoleDampingTests.cs) use the [§6.3 example above](#worked-checks) with the default parameters and a read-only span. The paper gives six decimal places. The absolute tolerances for both accelerations are 5 × 10⁻⁷ for `double` and 10⁻⁶ for `float`. The [two-pole tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) cover [unequal hinge coefficients](#unequal-hinges), [default damping with opposite pole directions](code-review.md#two-pole-damping-tests) and [cart drag](code-review.md#two-pole-cart-drag).

See the [independent integrator checks](#independent-checks-for-the-integrators), [Table 5 tests](experiments.md#table-5) and [graph tests](plots.md#winforms-graph). The other worked examples, [full search](experiments.md) and [independent dynamics check](verification.md#independent-dynamics-check) run outside xUnit.

### Unequal hinges

The [12 July damping decision](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L18) allows different hinge constructions. Commit `a761c4c` introduced separate coefficients. Equal defaults would conceal a mix-up, so the tests added in `1fb8a18` use unequal coefficients and swap the complete pole inputs in both precisions.

Both poles are upright on a 1 kg cart at rest. The long pole has mass 0.1 kg, `r = 0.5` m and damping 0.001 N m s/rad. The short pole has mass 0.2 kg, `r = 0.25` m and damping 0.004 N m s/rad. Only the short pole rotates, at 1 rad/s.

Its damping moment of 0.004 N m contributes `(3/4) × 0.004 / 0.25 = 0.012` N to the cart numerator. With +1 N applied, (50) gives `(1 + 0.012) / 1.075 = 1012/1075` m/s². Equation (51) gives `−1518/1075` and `−3294/1075` rad/s² for the long and short poles. Swapping poles swaps those outputs and leaves the cart acceleration fixed. The absolute tolerances are 1e−12 for double and 1e−6 for float.

**Why a separate damping test?** In the [§6.3 two-pole example](map.md#paper-and-review-records) the cart and both poles start at rest, so all damping terms vanish. Pole 1 is upright and pole 2 points horizontally right. With the masses, distances and force above and `g = 9.8` m/s², the local double-precision calculation gave +0.816327 m/s² for the cart and −1.224490 and +29.4 rad/s² for the poles, matching the paper.

### Independent checks for the integrators

In a disposable copy of `d1492e3`, all 13 tests still passed after replacing the last `_k4[i]` with `_k3[i]` in the two-pole double-precision RK4 sum. The timestep test compares three instances of the same method, so the mistake affected all three equally. The [generic implementation](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK4.cs) uses the correct fourth stage.

The [integrator tests](../src/CartPolePhysics.Tests/IntegratorTests.cs) exercise both pole counts, both precisions and all three methods. They use two local scenarios based on [the 7 December 2026 paper, (48)–(51) and §§6.2–6.3](map.md#paper-and-review-records). Use a 1 kg cart, a 0.5 kg pole with `r = 0.5` m and optionally a second of 0.25 kg with `r2 = 0.25` m. Set all damping to zero and `g = 2` m/s². Against the unmodified library at `57be734` the original 24 constant-acceleration and centre-of-mass cases passed. Repeating the deliberate RK4 mistake in a disposable copy failed just the two affected cases.

**Constant acceleration.** The poles can keep a fixed tilt when `g sin(θ) = a cos(θ)`. Set `a = g` and each pole to π/4 rad with zero angular velocity. Start the cart at 0 m moving right at 0.5 m/s. Apply total mass times `a`, hence +3 N or +3.5 N respectively.

After one 0.25 s [update](#one-update), expect 1 m/s, unchanged angles and zero angular velocities. Euler uses the initial velocity and gives 0.125 m. Heun and RK4 include `a t²/2` and give 0.1875 m. Check that `State` exposes the caller’s storage and compare each [component](terminology.md#state) with absolute tolerance 1e−12 for double or 1e−6 for float. All 12 combinations passed.

**Free motion.** To distinguish Heun from RK4, release from rest at `x = 0`, first angle π/4 rad and second angle −π/2 rad if present. Apply zero force. With no external horizontal force, the horizontal centre of mass `X = x + Σ(mᵢ rᵢ sin θᵢ) / m_tot` stays fixed in the continuous model. Evaluate `X` in double precision for both types of state. For steps of 0.125 s and 0.0625 s, take the largest absolute displacement from release in metres at the same four times (0.25, 0.5, 0.75 and 1 s).

Across both pole counts and precisions the coarse error divided by the fine error was 1.52–1.63 for Euler, 3.83–3.99 for Heun and 15.53–18.75 for RK4. The altered RK4 gave 1.87. These are local ratios rounded to two decimals. The test allows ratios of 1.2–2.5, 3–6 and 8–32 respectively and limits fine-step drift to 0.025, 0.002 and 0.000001 m. These bounds are specific to the chosen steps and inputs.

The [12 energy cases](experiments.md#energy-conservation-without-damping) use the same free motion and sample times. They check total mechanical energy in joules, which also tests the rods’ rotational inertia.
