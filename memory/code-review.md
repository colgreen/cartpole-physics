# C# review at `26c62d3`

The review covered all five [projects](../src/CartPolePhysics.sln) on 30 December 2026. The local checks used Windows x64, SDK 11.0.101 and .NET 10.0.16 unless stated otherwise. The original review at `8015682` recorded trials in disposable copies.

All agreed review items are complete. The fixes cover [two-pole output arguments](#two-outputs-sharing-a-variable), [console commands and reporting](#console-arguments-and-output), [regression tests](#regression-tests), [parameter and sampling limits](#parameter-and-sampling-limits) and [project settings](#project-settings). The [numerical checks](#verification) found no error in the built-in integrators.

## Two outputs sharing a variable

**Fixed after review.** [Two-pole `CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) now keeps the cart acceleration in a local for both poles. At `8015682`, passing one variable for the first two outputs let `thetaa1` overwrite `xa` before the calculation of `thetaa2`. The [integrators](physics.md#one-update) always used distinct locals. Use `out _` for unwanted results.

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

[Program.Main](../src/CartPoleConsole/Program.cs) now handles `--help` without writing files. Unknown switches, blank paths and extra arguments give usage on standard error and exit code 1 before any export. The [command-line tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) run the console in isolated directories. They check exit status and file contents, including [overwrites on valid exports](plots.md#reproduce-the-figures) in the current directory, a path with spaces and `./--example`.

At `46b9ae0` only the first argument mattered. Both `--help` and `--table-5` created a directory with six CSVs and returned success. The command `results --analyse` replaced a test file named `results/theta-RK1-tau0_001.csv` and wrote the other five. The new tests caught all three cases.

Both [analysis commands](../src/CartPoleConsole/PaperAnalysis.cs) now use invariant formatting. At `9e114b4`, running with a decimal comma and `~` as the negative sign changed all seven result lines of `--analyse`. With the fix, both full reports matched the original decimal-point output line for line under the same test culture. The [formatting test](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs) uses sample values to cover each line format without running the search.

## Regression tests

The original suite missed two deliberate changes in disposable copies. The new tests catch both.

**Table 5.** The [analysis tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs) share the console’s [reference calculation and peak-error measurement](../src/CartPoleConsole/PaperAnalysis.cs). For each method they check the [passing count and adjacent failure](experiments.md#table-5) against the strict 0.01 rad limit using finite, unrounded errors. A separate test checks doubling and bisection using errors exactly at the limit or one representable value below it.

In the original trial, replacing the running maximum with the latest absolute error changed the Heun passing count from 1,053 to 426. With the [Table 4 inputs and §6.2 method](experiments.md#table-5), the latter passes at 15 s but [exceeds the limit earlier](experiments.md#why-the-older-search-differs). Repeating the change with the 1 ms reference made the new test fail at 1,052 Heun steps in Debug and Release. Accepting equality instead failed four search cases in Release.

**Test runtime.** At `31d8232`, a disposable copy of `RunTable5` skipped only `FindPassingStepCount`. It used the [7 December 2026 paper’s §6.2 inputs and published counts](experiments.md#table-5), recomputed the reference and measured peak error at each passing count and its adjacent failure. The report matched the full search.

Local .NET 10.0.16 medians over three alternating pairs after one warm-up per version, timing the method with output captured in memory, were 61 ms for the six checks versus 804 ms for the full search in Release and 365 ms versus 4,548 ms in Debug. This is why routine tests measure just the six cases. Keep the [full console check](../AGENTS.md#checks-from-the-repository-root) for changes affecting the paper results.

### Two-pole cart drag

The hinge tests start with a stationary cart, so drag vanishes. The [cart drag tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) call [`CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) at release with [state](terminology.md#state) `[0, xv, 0, 0, 0, 0]` and the two-pole defaults except `b_c = 0.125` N s/m. Apply +0.125 N at +1 m/s or −0.25 N at −2 m/s.

These local cases follow [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). With both poles upright and no rotation, only `f − b_c*xv` remains in the numerator of (50). The inputs make this difference exactly zero in binary arithmetic. In both cases the cart acceleration (m/s²) and both angular accelerations (rad/s²) were exactly zero in `float` and `double`.

Removing `- b_c*xv` from (50) in a Release copy failed all four new cases. Replacing `xv` with its absolute value or its sign in separate copies failed only the two reverse cases. All 71 earlier tests passed in each copy.

## Parameter and sampling limits

### Mass and distance checks

The [equation constructors](physics.md#equations-of-motion) now require finite, positive cart and pole masses and distances from pivot to centre of mass. [Validation](../src/CartPolePhysics/ParameterValidation.cs) throws `ArgumentOutOfRangeException` naming the invalid argument. The [tests](../src/CartPolePhysics.Tests/EquationParameterTests.cs) cover both signs of zero, a negative value, `NaN` and both infinities for each argument in `float` and `double`. Gravity and damping are unchanged. Zero damping remains valid.

The original review tested zero mass and zero pivot distance separately on the only pole or on pole 2. Starting upright at rest with zero force and otherwise default inputs, one 0.01 s update produced at least one `NaN` in the [state](terminology.md#state) in all 12 combinations of model, method and precision. For RK4 the whole state became `NaN`. See the divisors in [§§5.2–5.3, (48)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). Checking individual inputs cannot rule out overflow or underflow in later calculations.

Colin wanted to keep parameter checks out of the simulation loop. The constructors check the inputs once and store them in read-only fields. Callers can pass the same equations instance to several integrators, as [Table 5](../src/CartPoleConsole/PaperAnalysis.cs) does across candidate runs. The existing [state length check](terminology.md#state) still applies to each call to `CalcAccelerations`.

**Local comparison with `07c68e0`.** On Windows x64, load the two Release builds in separate `AssemblyLoadContext` instances and verify their paths. On .NET 10.0.16 and 11.0.1, all 12 state traces matched bit for bit within each runtime from release through every 0.001 s step, both for [zero force through 15 s](terminology.md#state-storage-checks) and [alternating forces through 2 s](physics.md#sharing-the-derivative-calculation). Both [console reports](experiments.md) matched on .NET 10, including the three Table 5 failures adjacent to the passing counts. The six paper CSVs matched the tracked data after normalising line endings.

**Cost per step.** With `DOTNET_TieredCompilation=0`, the optimised x64 listings for `Update`, `CalcDerivative`, `CalcAccelerations` and the calling loops matched on each runtime after normalising addresses and the metadata token for the string `state` in the exception path. The new checks only appear at construction.

With default tiering on a Ryzen 7 PRO 5750GE, pin the measuring thread to one logical processor. Reset outside each timed loop of 15,000 zero-force steps. Warm all cases together for 4.2 s, then rotate cases and alternate build order over 96 pairs. Compare the median paired percentage change in ns/step across six fresh processes per runtime, reversing the order for three. One process per runtime also captured Tier 1 listings. The median across the six runs was within 0.5% of zero for every case. Individual runs varied from −11.7% to +14.7%, with no consistent slowdown. Neither build allocated managed memory in the warmed loops.

**Cost at construction.** For both pole counts and precisions, time batches of 20,000 constructions using the default values, storing each result in a volatile field. Warm all cases for 2.2 s and take 120 pairs, excluding pairs with garbage collection. Repeat in reverse order. Across both runtimes, supplying the values as arguments added 0.45–0.83 ns per equations instance to the median. The parameterless constructor added at most 0.4 ns for one pole and about 3 ns for two poles. Allocations were unchanged. Separating the throw or requesting inlining of the constructor or helper gave no consistent improvement.

### Recorder limits

The [one-pole](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) and [two-pole](../src/CartPoleConsole/DoublePole/CartDoublePoleSimulator.cs) recorders now [check the sampling inputs](../src/CartPoleConsole/SimulationSampling.cs) once at construction. The physics library keeps its existing timestep flexibility. See the [sampling contract](plots.md#console-sampling-options) and [tests in both precisions](../src/CartPolePhysics.Tests/SimulationSamplingTests.cs).

At `1dce765`, recording one second from upright rest in `double` with zero force and a −0.01 s step wrote only the header. A zero step threw `OverflowException` after the header and positive infinity gave a `NaN` release time. These now fail before writing. The count check uses the exclusive limit 2³¹ because converting `int.MaxValue` to `float` rounds up to that value. A separate check catches overflow of the final timestamp when rounding the count up.

**Loop bounds.** Both recorders yield the release separately and use `i < steps` with sample time `(i + 1) × Tau`. The [Table 5 measurement](../src/CartPoleConsole/PaperAnalysis.cs) uses the same bound and step numbering. Both [console reports](experiments.md) still matched `46b9ae0` line for line.

For a local Release check of each `double` recorder, override `Update` to increment cart position by one from zero. With a 1 s step and `int.MaxValue` steps, check time in seconds and the update count exactly against a `long` index at every sample. At `7728aaa` both loops yielded an extra sample at −2,147,483,648 s. Both fixed loops stopped after 2,147,483,648 samples including release. This exercises sampling without integrating the equations. Verify the DLLs as in [the earlier comparison](#verification).

**CSV timestamps.** At `28b6a23`, the [two-pole RK4 example](../src/CartPoleConsole/SimulationExamples.cs) wrote 0.062 s at the first update instead of the recorded 0.0625 s. Both recorders now use round-trip time formatting by default. The [CSV tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) read the time back exactly at release and after each of four 0.00025 s steps in both precisions. Only the [six paper files](plots.md#reproduce-the-figures) retain three decimal places.

## Project settings

Only [CartPolePhysics](../src/CartPolePhysics/CartPolePhysics.csproj) produces a NuGet package. [CartPoleConsole](../src/CartPoleConsole/CartPoleConsole.csproj), [CartPoleWinForms](../src/CartPoleWinForms/CartPoleWinForms.csproj) and both test projects explicitly set `IsPackable` and `GenerateDocumentationFile` to `false`. The tests already disabled packaging. The library keeps [XML documentation optional](map.md).

At `31d8232`, packing the solution in Release produced three packages. With the new settings, clean Debug and Release builds produced no project XML documentation files and `dotnet pack src/CartPolePhysics.sln` produced only the library package in each configuration. The [library XML check](map.md) still generated the API comments. Nothing was published.

The test runner reported a fallback to a private temporary directory because `VSTEST_ARTIFACTS_DIRECTORY` was missing. Changing only `Microsoft.NET.Test.Sdk` from 18.0.1 to 18.13.0 in both test projects reproduced the same notice under SDK 11.0.101.

## Verification

- The [Windows Release checks](../AGENTS.md#checks-from-the-repository-root) and the [XML documentation build](map.md) passed. See the [summary](summary.md#current-position) for the current test count. The optional `latest-recommended` analyzers flagged protected fields, the paper's parameter names and the deliberate array copies in [StateTests](../src/CartPolePhysics.Tests/StateTests.cs). Renaming the parameters would break named arguments.
- [Table 5](experiments.md#table-5) matched the 7 December 2026 paper, including all three adjacent failures. The [older search](experiments.md#why-the-older-search-differs) and [precision comparison](experiments.md#precision-comparison) matched the recorded results. All six [CSVs](plots.md#reproduce-the-figures) matched after normalising line endings. Both PNGs matched byte for byte.
- For the [two-pole fix](#two-outputs-sharing-a-variable), use the [alternating-force inputs](physics.md#sharing-the-derivative-calculation) for (48)–(51) and §6.3. On both .NET 10.0.16 and 11.0.1, states before and after the fix matched bit for bit at release and after every 0.001 s step through 2 s, across both pole counts, both precisions and all three methods. Verify which DLL each run loads. In a first attempt MSBuild selected a saved copy under the comparison project ahead of its `HintPath`.
- At the start of each of those 2,000 steps, use the computed accelerations to reconstruct each rod's centre acceleration from (5)–(6), adding cart acceleration horizontally. Calculate the hinge force from mass times acceleration and gravity. Check horizontal force balance for the system and the moment about each rod's centre with inertia `mr²/3`, including damping. Using double arithmetic for these checks, the absolute residuals stayed below 10⁻⁵ N and 10⁻⁵ N m for `float`, and 10⁻¹¹ N and 10⁻¹¹ N m for `double`. These local tolerances test the equations at the sampled states. They do not bound trajectory error.
