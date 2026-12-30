# C# review findings

## Review status

Both reviews on 30 December 2026 covered all five [projects](../src/CartPolePhysics.slnx). All agreed work is complete.

- **First review, `26c62d3` to `91ab1c4`.** The [shared output](#two-outputs-sharing-a-variable), [cart drag](#two-pole-cart-drag), [input limits](#parameter-and-sampling-limits), [packaging](verification.md#project-settings), [console](#console-arguments-and-output) and [Table 5](#table-5-tests) changes followed the findings in `8015682`.
- **Second review, `91ab1c4` to `0ca4da5`.** This led to the [rectangle zoom fix](plots.md#rectangle-zoom) and tests for [default hinge damping](#two-pole-damping-tests) and the [precision report](experiments.md#precision-report-tests).
- **Deferred.** Colin [kept the existing CSV exporter](plots.md#partial-csv-exports). Use a fresh directory and check the exit code before plotting.

The [independent checks](verification.md#physics-checks-outside-the-test-suite) found no error in the equations or built-in integrators. See the [Windows results](verification.md#windows-builds-and-tests).

## Two outputs sharing a variable

**Fixed in `09e176d`.** [Two-pole `CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) now keeps the cart acceleration in a local for both poles. At `8015682`, passing one variable for the first two outputs let `thetaa1` overwrite `xa` before the calculation of `thetaa2`. The [integrators](physics.md#one-update) always used distinct locals. Use `out _` for unwanted results.

```csharp
using CartPolePhysics.DoublePole;

var eq = new CartDoublePoleEquations<double>();
double[] state = new double[6];
eq.CalcAccelerations(state, 1, out _, out _, out double second);
eq.CalcAccelerations(state, 1, out double unused, out unused, out double aliased);
```

The [7 December 2026 paper, §5.3 (50)–(51)](map.md#paper-and-review-records) uses the same cart acceleration for both poles. With the library defaults, both poles upright at rest at the origin and +1 N at release, (50) gives a positive cart acceleration. Equation (51) therefore gives a negative angular acceleration for pole 2. Before the fix the local `double` results above were −14.59854 and +21.89781 rad/s² respectively, rounded for display. The sign also reversed with `float`. These are instantaneous checks with no integration step.

The [regression tests](../src/CartPolePhysics.Tests/StateTests.cs#L165-L188) require the same negative third output from both calls in each precision. In the [alternating-force check](physics.md#alternating-force-check), sharing outputs changed the result at the start of every two-pole step before the fix. All calls matched exactly afterwards.

## Console arguments and output

[Program.Main](../src/CartPoleConsole/Program.cs) handles `--help` without writing files. Unknown switches, blank paths and extra arguments give usage on standard error and exit code 1 before export. Before `3eb0941`, even `--help` created six CSVs and `results --analyse` could overwrite files in `results`. [Command-line tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) check exit status and file contents in isolated directories, including [valid overwrites](plots.md#reproduce-the-figures), paths with spaces and `./--example`.

Since `1dce765` both [analysis reports](../src/CartPoleConsole/PaperAnalysis.cs) use invariant numbers. The [formatting test](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L13-L36) uses a decimal comma and `~` as the negative sign to catch culture-dependent output. The [precision tests](experiments.md#precision-report-tests) check the calculation separately.

## Regression tests

### Table 5 tests

The [analysis tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L79-L112) use the console’s [1 ms RK4 reference](../src/CartPoleConsole/PaperAnalysis.cs#L51-L95) to check finite, unrounded peak errors at each [published count and its coarser neighbour](experiments.md#table-5). Checking only the final angle would wrongly pass Heun at 1,052 steps because the error exceeds the limit before 15 s. A separate test checks the strict inequality during doubling and bisection by supplying either 0.01 rad or the next smaller `double`.

At `31d8232` the six cases took under a tenth of the full search time in Debug and Release (local .NET 10.0.16 medians over three alternating pairs after warm-up). Run the [full search](../AGENTS.md#checks-from-the-repository-root) after changes affecting paper results.

### Two-pole cart drag

Cart drag vanishes in the [hinge tests](physics.md#unequal-hinges) because the cart starts at rest. The [cart drag tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) call [`CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) at release with [state](terminology.md#state) `[0, xv, 0, 0, 0, 0]` and the two-pole defaults except `b_c = 0.125` N s/m. Apply +0.125 N at +1 m/s or −0.25 N at −2 m/s.

These local cases follow [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). With both poles upright and no rotation, only `f − b_c*xv` remains in the numerator of (50). The inputs make this difference exactly zero in binary arithmetic. In both cases the cart acceleration (m/s²) and both angular accelerations (rad/s²) were exactly zero in `float` and `double`.

All four cases caught a missing drag term. Only the reverse cases caught replacing `xv` with its absolute value or its sign.

### Two-pole damping tests

The [original hinge tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L9-L59) put both poles upright, so both cosines are one. The [integrator checks](../src/CartPolePhysics.Tests/IntegratorTests.cs#L229-L266) disable damping and the [graph test](../src/CartPoleWinForms.Tests/GraphScaleTests.cs#L31-L50) uses the same model for its expected trajectory. At `91ab1c4` these tests still passed when a trial used pole 1’s cosine in [pole 2’s damping term](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs#L114-L133) and when a separate trial changed [pole 2’s default](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs#L28-L39).

**Regression tests added in `0ca4da5`.** The [four cases](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L61-L95) use the [two-pole defaults](physics.md#equations-of-motion) and call `CalcAccelerations` at release, without stepping. Keep the cart and one upright pole at rest at the origin. Give the other pole angle π rad and angular velocity ω = +1 rad/s. In [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records), the moving pole's cosine is −1. Setting `f = 3 b_p ω / (4 r)` cancels its contribution to the cart force. The stationary pole has zero angular acceleration. The moving one has angular acceleration `−3 b_p ω / (4 m r²)`.

| Moving pole | Force (N) | Cart (m/s²) | Pole 1 (rad/s²) | Pole 2 (rad/s²) |
| --- | ---: | ---: | ---: | ---: |
| 1 | +0.0015 | 0 | −0.03 | 0 |
| 2 | +0.015 | 0 | 0 | −30 |

These are local test expectations. The absolute tolerance is 10⁻¹² in each acceleration column for `double`. For `float`, the tests allow 10⁻⁶ m/s² and 3 × 10⁻⁵ rad/s² for the rounded inputs, including π.

All four cases passed. Using the other pole’s cosine or changing a default coefficient caused failures in both precisions when the affected pole moved.

## Parameter and sampling limits

### Mass and distance checks

Since `31d8232`, the [equation constructors](physics.md#equations-of-motion) require finite, positive cart and pole masses and distances from pivot to centre of mass. [Validation](../src/CartPolePhysics/ParameterValidation.cs) throws `ArgumentOutOfRangeException` naming the invalid argument. The [tests](../src/CartPolePhysics.Tests/EquationParameterTests.cs) cover both signs of zero, a negative value, `NaN` and both infinities for each argument in `float` and `double`. Gravity and damping are unchanged. Zero damping remains valid.

The original review tested zero mass and zero pivot distance separately on the only pole or on pole 2. Starting upright at rest with zero force and otherwise default inputs, one 0.01 s update produced at least one `NaN` in the [state](terminology.md#state) in all 12 combinations of model, method and precision. For RK4 the whole state became `NaN`. See the divisors in [§§5.2–5.3, (48)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). Checking individual inputs cannot rule out overflow or underflow in later calculations.

Colin wanted to keep parameter checks out of the simulation loop. The constructors check the inputs once and store them in read-only fields. Callers can pass the same equations instance to several integrators, as [Table 5](../src/CartPoleConsole/PaperAnalysis.cs) does across candidate runs. The existing [state length check](terminology.md#state) still applies to each call to `CalcAccelerations`.

**Local checks against `07c68e0`.** On Windows x64 Release (.NET 10.0.16 and 11.0.1), all 12 state traces matched bit for bit within each runtime at release and every step end for [zero force](terminology.md#zero-force-comparison) and [alternating forces](physics.md#alternating-force-check). With tiering off, the optimised update, derivative and acceleration code matched after normalising addresses and metadata. With default tiering, six processes per runtime showed no consistent per-step slowdown. The checks added a small construction cost without extra allocations. Moving the throw or requesting inlining gave no consistent gain.

### Recorder limits

Both [recorders](plots.md#console-sampling-options) use [SimulationSampling](../src/CartPoleConsole/SimulationSampling.cs) to validate inputs before writing a header. Invalid timesteps used to leave partial output or a `NaN` release time. The [step count](plots.md#sample-times) must be below 2³¹ because converting `int.MaxValue` to `float` rounds up to that value. Check the final timestamp separately because rounding the count up can overflow it. [Sampling tests](../src/CartPolePhysics.Tests/SimulationSamplingTests.cs) cover both precisions.

**Loop bounds.** An inclusive loop at `int.MaxValue` wrapped to a negative index. Since `28b6a23`, both recorders yield release separately and use `i < steps` with time `(i + 1) × Tau`. The [Table 5 measurement](../src/CartPoleConsole/PaperAnalysis.cs) uses the same bound and numbering. In a local Release check with a 1 s step and `int.MaxValue` updates, both `double` recorders yielded exactly 2³¹ samples including release. A stub added one to cart position per step. Time in seconds and position matched a `long` index throughout.

**CSV timestamps.** Three decimal places rounded the first update time in the [two-pole RK4 example](../src/CartPoleConsole/SimulationExamples.cs) from 0.0625 s to 0.062 s. Only the [six paper files](plots.md#reproduce-the-figures) retain that format. The [CSV tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) check exact round trips at release and after each of four 0.00025 s steps in both precisions.
