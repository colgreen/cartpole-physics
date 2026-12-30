# C# review findings

## Review status

Both reviews on 30 December 2026 covered all five [projects](../src/CartPolePhysics.sln). The first started at `26c62d3`. Commit `8015682` records its findings and trials in disposable copies. The agreed fixes were in place by `91ab1c4`, when the second review examined all 33 C# files.

The [rectangle zoom fix](plots.md#rectangle-zoom) and tests for [default hinge damping](#two-pole-damping-tests) and the [precision report](experiments.md#precision-report-tests) completed the agreed work. Colin [deferred changes to CSV export](plots.md#partial-csv-exports). Use a fresh directory and check the exit code before plotting.

The [independent checks](verification.md#physics-checks-outside-the-test-suite) found no error in the equations or built-in integrators. See [build and verification](verification.md) for the Windows x64 environment, test counts, console and figure checks, and NuGet settings.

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

The [regression tests](../src/CartPolePhysics.Tests/StateTests.cs) check that the third output is negative and identical across both calls. Both precisions failed before the fix and passed afterwards. With the [alternating-force inputs](physics.md#sharing-the-derivative-calculation), repeat the comparison at the start of each step for two-pole Euler, Heun and RK4. Per precision and runtime, all 6,000 calls with shared outputs differed from the separate outputs before the fix and all matched exactly afterwards.

## Console arguments and output

Since `3eb0941`, [Program.Main](../src/CartPoleConsole/Program.cs) handles `--help` without writing files. Unknown switches, blank paths and extra arguments give usage on standard error and exit code 1 before any export. The [command-line tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) run the console in isolated directories. They check exit status and file contents, including [overwrites on valid exports](plots.md#reproduce-the-figures) in the current directory, a path with spaces and `./--example`.

At `46b9ae0` only the first argument mattered. Both `--help` and `--table-5` created a directory with six CSVs and returned success. The command `results --analyse` replaced a test file named `results/theta-RK1-tau0_001.csv` and wrote the other five. The new tests caught all three cases.

Commit `1dce765` gave `--analyse` the same [invariant number formatting](../src/CartPoleConsole/PaperAnalysis.cs) as `--table5`. At `9e114b4`, running with a decimal comma and `~` as the negative sign changed all seven result lines of `--analyse`. With the fix, both full reports matched the original decimal-point output line for line under the same test culture. The [formatting test](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs) uses sample values to cover each line format without running the search. The [precision report tests](experiments.md#precision-report-tests) check the calculation separately.

## Regression tests

**Table 5.** The [analysis tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs) share the console’s [reference calculation and peak-error measurement](../src/CartPoleConsole/PaperAnalysis.cs). For each method they check the [passing count and adjacent failure](experiments.md#table-5) against the strict 0.01 rad limit using finite, unrounded errors. A separate test checks doubling and bisection using errors exactly at the limit or one representable value below it.

The tests added in `9e114b4` catch two deliberate changes that passed the original suite. In the first trial, replacing the running maximum with the latest absolute error changed the Heun passing count from 1,053 to 426. With the [Table 4 inputs and §6.2 method](experiments.md#table-5), the latter passes at 15 s but [exceeds the limit earlier](experiments.md#why-the-older-search-differs). Repeating the change with the 1 ms reference made the new test fail at 1,052 Heun steps in Debug and Release. Accepting equality instead failed four search cases in Release.

**Test runtime.** At `31d8232`, a disposable copy of `RunTable5` skipped only `FindPassingStepCount`. It used the [7 December 2026 paper’s §6.2 inputs and published counts](experiments.md#table-5), recomputed the reference and measured peak error at each passing count and its adjacent failure. The report matched the full search.

Local .NET 10.0.16 medians over three alternating pairs after one warm-up per version, timing the method with output captured in memory, were 61 ms for the six checks versus 804 ms for the full search in Release and 365 ms versus 4,548 ms in Debug. This is why routine tests measure just the six cases. Keep the [full console check](../AGENTS.md#checks-from-the-repository-root) for changes affecting the paper results.

### Two-pole cart drag

Cart drag vanishes in the [hinge tests](physics.md#unequal-hinges) because the cart starts at rest. The [cart drag tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) call [`CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) at release with [state](terminology.md#state) `[0, xv, 0, 0, 0, 0]` and the two-pole defaults except `b_c = 0.125` N s/m. Apply +0.125 N at +1 m/s or −0.25 N at −2 m/s.

These local cases follow [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). With both poles upright and no rotation, only `f − b_c*xv` remains in the numerator of (50). The inputs make this difference exactly zero in binary arithmetic. In both cases the cart acceleration (m/s²) and both angular accelerations (rad/s²) were exactly zero in `float` and `double`.

Removing `- b_c*xv` from (50) in a Release copy failed all four new cases. Replacing `xv` with its absolute value or its sign in separate copies failed only the two reverse cases. All 71 earlier tests passed in each copy.

### Two-pole damping tests

The [original hinge tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L9-L59) use different coefficients but both poles are upright. Both cosines are one. The [integrator checks](../src/CartPolePhysics.Tests/IntegratorTests.cs#L229-L266) set damping to zero. The [graph test](../src/CartPoleWinForms.Tests/GraphScaleTests.cs#L31-L50) generates its expected trajectory with the same model and defaults as the graph.

At `91ab1c4`, all 109 Release tests passed in two separate copies of [CartDoublePoleEquations](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs). One used `cos_theta` instead of `cos_theta2` in the second pivot's contribution to (50). The other changed the default `b_p2` from 0.001 to 0.0001 N m s/rad. The current implementation has the correct cosine and default.

**Regression tests added in `0ca4da5`.** The [four cases](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L61-L95) use the [two-pole defaults](physics.md#equations-of-motion) and call `CalcAccelerations` at release, without stepping. Keep the cart and one upright pole at rest at the origin. Give the other pole angle π rad and angular velocity ω = +1 rad/s. In [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records), the moving pole's cosine is −1. Setting `f = 3 b_p ω / (4 r)` cancels its contribution to the cart force. The stationary pole has zero angular acceleration. The moving one has angular acceleration `−3 b_p ω / (4 m r²)`.

| Moving pole | Force (N) | Cart (m/s²) | Pole 1 (rad/s²) | Pole 2 (rad/s²) |
| --- | ---: | ---: | ---: | ---: |
| 1 | +0.0015 | 0 | −0.03 | 0 |
| 2 | +0.015 | 0 | 0 | −30 |

These are local test expectations. The absolute tolerance is 10⁻¹² in each acceleration column for `double`. For `float`, the tests allow 10⁻⁶ m/s² and 3 × 10⁻⁵ rad/s² for the rounded inputs, including π.

All four checks passed on the unchanged equations. In separate Release copies, changing either pole's cosine in the damping term or its default damping coefficient caused exactly two failures, one in each precision with that pole moving.

## Parameter and sampling limits

### Mass and distance checks

Since `31d8232`, the [equation constructors](physics.md#equations-of-motion) require finite, positive cart and pole masses and distances from pivot to centre of mass. [Validation](../src/CartPolePhysics/ParameterValidation.cs) throws `ArgumentOutOfRangeException` naming the invalid argument. The [tests](../src/CartPolePhysics.Tests/EquationParameterTests.cs) cover both signs of zero, a negative value, `NaN` and both infinities for each argument in `float` and `double`. Gravity and damping are unchanged. Zero damping remains valid.

The original review tested zero mass and zero pivot distance separately on the only pole or on pole 2. Starting upright at rest with zero force and otherwise default inputs, one 0.01 s update produced at least one `NaN` in the [state](terminology.md#state) in all 12 combinations of model, method and precision. For RK4 the whole state became `NaN`. See the divisors in [§§5.2–5.3, (48)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). Checking individual inputs cannot rule out overflow or underflow in later calculations.

Colin wanted to keep parameter checks out of the simulation loop. The constructors check the inputs once and store them in read-only fields. Callers can pass the same equations instance to several integrators, as [Table 5](../src/CartPoleConsole/PaperAnalysis.cs) does across candidate runs. The existing [state length check](terminology.md#state) still applies to each call to `CalcAccelerations`.

**Local comparison with `07c68e0`.** On Windows x64, load the two Release builds in separate `AssemblyLoadContext` instances and verify their paths. On .NET 10.0.16 and 11.0.1, all 12 state traces matched bit for bit within each runtime from release through every 0.001 s step, both for [zero force through 15 s](terminology.md#state-storage-checks) and [alternating forces through 2 s](physics.md#sharing-the-derivative-calculation). Both [console reports](experiments.md) matched on .NET 10, including the three Table 5 failures adjacent to the passing counts. The six paper CSVs matched the tracked data after normalising line endings.

**Cost per step.** With `DOTNET_TieredCompilation=0`, the optimised x64 listings for `Update`, `CalcDerivative`, `CalcAccelerations` and the calling loops matched on each runtime after normalising addresses and the metadata token for the string `state` in the exception path. The new checks only appear at construction.

With default tiering on a Ryzen 7 PRO 5750GE, pin the measuring thread to one logical processor. Reset outside each timed loop of 15,000 zero-force steps. Warm all cases together for 4.2 s, then rotate cases and alternate build order over 96 pairs. Compare the median paired percentage change in ns/step across six fresh processes per runtime, reversing the order for three. One process per runtime also captured Tier 1 listings. The median across the six runs was within 0.5% of zero for every case. Individual runs varied from −11.7% to +14.7%, with no consistent slowdown. Neither build allocated managed memory in the warmed loops.

**Cost at construction.** For both pole counts and precisions, time batches of 20,000 constructions using the default values, storing each result in a volatile field. Warm all cases for 2.2 s and take 120 pairs, excluding pairs with garbage collection. Repeat in reverse order. Across both runtimes, supplying the values as arguments added 0.45–0.83 ns per equations instance to the median. The parameterless constructor added at most 0.4 ns for one pole and about 3 ns for two poles. Allocations were unchanged. Separating the throw or requesting inlining of the constructor or helper gave no consistent improvement.

### Recorder limits

Commit `7728aaa` added [construction checks](../src/CartPoleConsole/SimulationSampling.cs) to both [recorders](plots.md#console-sampling-options), leaving timestep choice in the library to the caller. The [sampling tests](../src/CartPolePhysics.Tests/SimulationSamplingTests.cs) cover both precisions.

At `1dce765`, recording one second from upright rest in `double` with zero force and a −0.01 s step wrote only the header. A zero step threw `OverflowException` after the header and positive infinity gave a `NaN` release time. These now fail before writing. The count check uses the exclusive limit 2³¹ because converting `int.MaxValue` to `float` rounds up to that value. A separate check catches overflow of the final timestamp when rounding the count up.

**Loop bounds.** Since `28b6a23`, both recorders yield the release separately and use `i < steps` with sample time `(i + 1) × Tau`. The [Table 5 measurement](../src/CartPoleConsole/PaperAnalysis.cs) uses the same bound and step numbering. Both [console reports](experiments.md) still matched `46b9ae0` line for line.

For a local Release check of each `double` recorder, override `Update` to increment cart position by one from zero. With a 1 s step and `int.MaxValue` steps, check time in seconds and the update count exactly against a `long` index at every sample. At `7728aaa` both loops yielded an extra sample at −2,147,483,648 s. Both fixed loops stopped after 2,147,483,648 samples including release. This exercises sampling without integrating the equations. Verify the DLLs as in [the earlier comparison](verification.md#force-and-moment-balance).

**CSV timestamps.** At `28b6a23`, the [two-pole RK4 example](../src/CartPoleConsole/SimulationExamples.cs) wrote 0.062 s at the first update instead of the recorded 0.0625 s. Since `91ab1c4`, both recorders use round-trip time formatting by default. The [CSV tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) read the time back exactly at release and after each of four 0.00025 s steps in both precisions. Only the [six paper files](plots.md#reproduce-the-figures) retain three decimal places.
