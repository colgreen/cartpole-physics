# C# review at `26c62d3`

The review covered all five [projects](../src/CartPolePhysics.sln) on 30 December 2026. The local checks used Windows x64, SDK 11.0.101 and .NET 10.0.16 unless stated otherwise. The original review at `8015682` recorded trials in disposable copies.

The [two-pole output bug](#two-outputs-sharing-a-variable) is fixed and the tests now cover [cart drag](#two-pole-cart-drag). The next recommendation is to prevent [unintended CSV writes](#console-arguments-and-output), then add [tests for Table 5](#regression-tests). The [numerical checks](#verification) found no error in the built-in integrators.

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

[Program.Main](../src/CartPoleConsole/Program.cs) only inspects the first argument. In an empty working directory, `--help` and `--table-5` each created a directory with six CSVs and returned success. With a test file named `results/theta-RK1-tau0_001.csv`, `results --analyse` replaced that file, wrote the other five and returned success. [Overwriting on a valid export](plots.md#reproduce-the-figures) is documented.

Handle help explicitly and reject extra arguments and unknown switches before opening files. Keep the zero-argument and single-directory forms. A path such as `./--example` can still name a directory starting with dashes. Test both exit status and preservation of an existing file. For reproducible reports, also use invariant number formatting in [`--analyse`](../src/CartPoleConsole/PaperAnalysis.cs). With a comma decimal separator that report mixes decimal commas with comma separators, while `--table5` and the CSVs keep decimal points.

## Regression tests

The original suite missed two deliberate changes in disposable copies. The additional checks passed on the original code and failed on the corresponding modified copy.

**Table 5 remains open.** Replacing the running maximum in [`MeasurePeakAngleError`](../src/CartPoleConsole/PaperAnalysis.cs) with the latest absolute error changed the Heun passing count from 1,053 to 426. With the [Table 4 inputs and §6.2 method](experiments.md#table-5), the latter passes at 15 s but [exceeds the 0.01 rad limit earlier](experiments.md#why-the-older-search-differs). The modified calculation still used the 1 ms reference. Return the three pairs of counts and errors from the search so tests can check the [published counts and adjacent failures](experiments.md#table-5) with finite, unrounded errors on the correct side of the strict threshold. The trial checked the printed report.

### Two-pole cart drag

The hinge tests start with a stationary cart, so drag vanishes. The [cart drag tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) call [`CalcAccelerations`](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) at release with [state](terminology.md#state) `[0, xv, 0, 0, 0, 0]` and the two-pole defaults except `b_c = 0.125` N s/m. Apply +0.125 N at +1 m/s or −0.25 N at −2 m/s.

These local cases follow [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). With both poles upright and no rotation, only `f − b_c*xv` remains in the numerator of (50). The inputs make this difference exactly zero in binary arithmetic. In both cases the cart acceleration (m/s²) and both angular accelerations (rad/s²) were exactly zero in `float` and `double`.

Removing `- b_c*xv` from (50) in a Release copy failed all four new cases. Replacing `xv` with its absolute value or its sign in separate copies failed only the two reverse cases. All 71 earlier tests passed in each copy.

## Parameter and sampling limits

The [equation constructors](physics.md#equations-of-motion) accept values outside the physical domain of §§5.2–5.3. Starting at upright rest with zero force and otherwise default inputs, set the only pole's mass or pivot distance to zero, or do so for pole 2. One 0.01 s update produced at least one `NaN` in the [state](terminology.md#state) in each of the 12 combinations of model, method and precision. For RK4 the whole state became `NaN`.

Consider checking for finite positive masses and distances at construction, or documenting those preconditions if callers rely on permissive inputs. Adding exceptions changes the public contract. Keep zero damping valid. The [one-pole](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) and [two-pole](../src/CartPoleConsole/DoublePole/CartDoublePoleSimulator.cs) recorders can check their own forward sampling requirements independently.

| Local check | Observation | Recommendation |
| --- | --- | --- |
| Record one second from upright rest in `double` with zero force | A step of −0.01 s wrote only the header, zero threw `OverflowException` after the header, and positive infinity gave a `NaN` release time. | Check for a finite positive step, a finite nonnegative duration and a representable step count before writing. |
| `steps == int.MaxValue` with a 1 s step in either `double` recorder | The inclusive loop wraps to `int.MinValue` and continues. To isolate the boundary, I moved the iterator counter to one before the final step after reading the release. | Yield the release separately, loop with `i < steps` and sample at `(i + 1) * Tau`. |
| [Two-pole RK4 example](../src/CartPoleConsole/SimulationExamples.cs), first update | The in-memory time is 0.0625 s. The CSV writes 0.062 s. With a 0.00025 s step, distinct samples can share a timestamp. | Keep `F3` for the [paper files](plots.md#reproduce-the-figures) and allow round-trip time formatting for other steps. Update the [tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) that deliberately expect three decimal places. |

## Project settings

If the library is distributed on its own, enable `GenerateDocumentationFile` in [CartPolePhysics](../src/CartPolePhysics/CartPolePhysics.csproj) and set `IsPackable` to `false` in [CartPoleConsole](../src/CartPoleConsole/CartPoleConsole.csproj) and [CartPoleWinForms](../src/CartPoleWinForms/CartPoleWinForms.csproj). A local Release `dotnet pack` of the solution produced three packages by default and omitted the library XML. With those settings it produced only the library package, with the XML and DLL together. The build with warnings as errors and all 69 tests passed. Nothing was published.

The test runner reported a fallback to a private temporary directory because `VSTEST_ARTIFACTS_DIRECTORY` was missing. Changing only `Microsoft.NET.Test.Sdk` from 18.0.1 to 18.13.0 in both test projects reproduced the same notice under SDK 11.0.101.

## Verification

- The [Windows Release checks](../AGENTS.md#checks-from-the-repository-root) and the [XML documentation build](map.md) passed during the review. Including the shared-output and cart drag cases, Debug and Release each passed 70 physics, console and sampler tests and five offscreen graph tests. The optional `latest-recommended` analyzers flagged protected fields, the paper's parameter names and the deliberate array copies in [StateTests](../src/CartPolePhysics.Tests/StateTests.cs). Renaming the parameters would break named arguments.
- [Table 5](experiments.md#table-5) matched the 7 December 2026 paper, including all three adjacent failures. The [older search](experiments.md#why-the-older-search-differs) and [precision comparison](experiments.md#precision-comparison) matched the recorded results. All six [CSVs](plots.md#reproduce-the-figures) matched after normalising line endings. Both PNGs matched byte for byte.
- For the [two-pole fix](#two-outputs-sharing-a-variable), use the [alternating-force inputs](physics.md#sharing-the-derivative-calculation) for (48)–(51) and §6.3. On both .NET 10.0.16 and 11.0.1, states before and after the fix matched bit for bit at release and after every 0.001 s step through 2 s, across both pole counts, both precisions and all three methods. Verify which DLL each run loads. In a first attempt MSBuild selected a saved copy under the comparison project ahead of its `HintPath`.
- At the start of each of those 2,000 steps, use the computed accelerations to reconstruct each rod's centre acceleration from (5)–(6), adding cart acceleration horizontally. Calculate the hinge force from mass times acceleration and gravity. Check horizontal force balance for the system and the moment about each rod's centre with inertia `mr²/3`, including damping. Using double arithmetic for these checks, the absolute residuals stayed below 10⁻⁵ N and 10⁻⁵ N m for `float`, and 10⁻¹¹ N and 10⁻¹¹ N m for `double`. These local tolerances test the equations at the sampled states. They do not bound trajectory error.
