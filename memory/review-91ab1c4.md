# C# review at `91ab1c4`

The 30 December 2026 review covered all 33 C# files and five [projects](../src/CartPolePhysics.sln) on Windows x64 with SDK 11.0.101 and .NET 10.0.16.

## Review status

[Rectangle zoom](#rectangle-zoom) is fixed. The [two-pole damping](#two-pole-damping-tests) and [precision report](#precision-report-tests) regression tests are in place. The [CSV export issue](#partial-csv-exports) remains deferred.

The [independent dynamics check](#independent-dynamics-check) found no error in the equations or integrators. The [NuGet metadata](#projects-and-verification) is a separate consideration if the library is distributed. See the [repository checks](../AGENTS.md#checks-from-the-repository-root) for commands to rerun after changes.

## Partial CSV exports

**Use a fresh directory for each export and check the exit code before plotting.** [GenerateFigureData](../src/CartPoleConsole/Program.cs#L67-L95) opens each final filename with `new StreamWriter(filename)` in turn. A later failure can leave an apparently complete set with files from different runs. The [Figure 6 script](../r-ggplot2/ggplot-script-euler-vs-RK4.R) would read one file from each run in the case below.

To reproduce on Windows, put the text `sentinel` in the six [figure files](plots.md#reproduce-the-figures) in a scratch directory. Hold `theta-RK4-tau0_001.csv` open with `FileShare.None` and run the Release console with that directory as its sole argument. All three Euler files were replaced before an unhandled `IOException` stopped the process with a nonzero exit code. The three RK4 files kept their old contents. The [command tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) cover malformed arguments and successful overwrites. They do not cover an I/O failure during a valid export.

**Deferred on 30 December 2026.** Colin prefers to keep the exporter simple for this rare case. The six files are easy to regenerate, and the [plotting workflow](plots.md#reproduce-the-figures) already stops on a failed export. Opening all six files before truncating any would catch the lock above but would still leave the set vulnerable to a failure during writing. Staging and rollback would add more complexity. If revisited, check that a locked fourth file leaves all six originals intact and a successful retry replaces them all.

## Rectangle zoom

**Fixed on 30 December 2026.** [Form1](../src/CartPoleWinForms/Form1.cs#L47-L59) now calls [AlignTimeAxes](../src/CartPoleWinForms/Form1.cs#L91-L110) on each pane's `AxisChangeEvent` as well as on zoom and resize. During a left-button rectangle zoom, ZedGraph 5.2.1 raises `ZoomEvent` before recalculating the tick formats. Measuring the labels only at that point let one plot shift relative to the bottom time axis even with identical time ranges.

The [earlier check](plots.md#winforms-graph) reported alignment to within one pixel on zoom and pan. Its gesture and coordinates are unknown. The following local checks at `91ab1c4` used the same one-pixel tolerance and [graph simulation](plots.md#winforms-graph).

- On an STA thread at 96 DPI, initialise as in [Program](../src/CartPoleWinForms/Program.cs), set the form's client area to 800 × 450 pixels and call `DrawToBitmap` on the graph. Send a left mouse down at (361, 206) and up at (461, 215) in the cart-position panel. Render again. The position tick format changed from `f2` at the event to `f3` afterwards. The 6 s grid line appeared at x ≈ 87 px in the middle panel and x ≈ 79 px in the other two. Repainting preserved the offset.
- Repeat on a fresh form for each panel, at 480 × 350, 640 × 400, 800 × 450 and 1280 × 720. Start 40% across and down the chart rectangle, truncating each resulting coordinate to an integer. Drag 100 px right and 9 or 30 px down. In 18 of 24 cases at least one edge differed by more than a pixel.
- With the same panels, sizes and starting points, wheel zoom (one or twenty +120 events), middle-button pan by the same offsets and undoing a rectangle zoom each kept all 24 cases within tolerance. This may explain the earlier observation.

**Verification.** The [regression test](../src/CartPoleWinForms.Tests/GraphScaleTests.cs#L86-L133) drives the 800 × 450 drag through the offscreen control. It failed on the original code by 8.02 px and now passes. It checks the shared time limits and both edges after zoom and verifies that undo restores the original limits and edges. Both Debug and Release built without warnings and passed all 104 physics, console and sampler tests and six WinForms tests.

Repeating the checks above in Release on .NET 10.0.16 at 96 DPI gave identical time limits and less than 0.001 px spread at either edge across the three panels in all 24 cases for each gesture, including repaint and undo after the drag. In the 800 × 450 example the initial image and the image after undo each matched the original initial image byte for byte.

**Why keep both events?** [ZedGraph 5.2.1](https://www.nuget.org/packages/ZedGraph/5.2.1) documents [`IsSynchronizeXAxes`](https://zedgraph.github.io/master/api/ZedGraph.ZedGraphControl.html#ZedGraph_ZedGraphControl_IsSynchronizeXAxes) as matching scale ranges. The form aligns the chart edges. [`ZoomEvent`](https://zedgraph.github.io/master/api/ZedGraph.ZedGraphControl.html#ZedGraph_ZedGraphControl_ZoomEvent) gives no guarantee that tick formatting has finished.

An offscreen check on .NET 11.0.1 traced the same event order in the form and in a plain 800 × 450 ZedGraph control with one pane (x range 0–15, y range −0.05–0.10). For the drag above, `ZoomEvent` saw the new range and old `f2` format. The pane's [`AxisChangeEvent`](https://zedgraph.github.io/v5.2/api/ZedGraph.GraphPane.html#ZedGraph_GraphPane_AxisChangeEvent) then saw `f3`. For a +120 wheel step at the same starting point, axis changes preceded `ZoomEvent`. Undoing either gesture with `ZoomOut` raised `ZoomEvent` without an `AxisChangeEvent`.

## Two-pole damping tests

The [original hinge tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L9-L59) use different coefficients but both poles are upright. Both cosines are one. The [integrator checks](../src/CartPolePhysics.Tests/IntegratorTests.cs#L229-L266) set damping to zero. The [graph test](../src/CartPoleWinForms.Tests/GraphScaleTests.cs#L31-L50) generates its expected trajectory with the same model and defaults as the graph.

At `91ab1c4`, all 109 Release tests passed in two separate copies of [CartDoublePoleEquations](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs). One used `cos_theta` instead of `cos_theta2` in the second pivot's contribution to (50). The other changed the default `b_p2` from 0.001 to 0.0001 N m s/rad. The current implementation has the correct cosine and default.

**Regression tests added on 30 December 2026.** The [four cases](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs#L61-L95) use the [two-pole defaults](physics.md#equations-of-motion) and call `CalcAccelerations` at release, without stepping. Keep the cart and one upright pole at rest at the origin. Give the other pole angle π rad and angular velocity ω = +1 rad/s. In [§5.3 (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records), the moving pole's cosine is −1. Setting `f = 3 b_p ω / (4 r)` cancels its contribution to the cart force. The stationary pole has zero angular acceleration. The moving one has angular acceleration `−3 b_p ω / (4 m r²)`.

| Moving pole | Force (N) | Cart (m/s²) | Pole 1 (rad/s²) | Pole 2 (rad/s²) |
| --- | ---: | ---: | ---: | ---: |
| 1 | +0.0015 | 0 | −0.03 | 0 |
| 2 | +0.015 | 0 | 0 | −30 |

These are local test expectations. The absolute tolerance is 10⁻¹² in each acceleration column for `double`. For `float`, the tests allow 10⁻⁶ m/s² and 3 × 10⁻⁵ rad/s² for the rounded inputs, including π.

All four checks passed on the unchanged equations. In separate Release copies, changing either pole's cosine in the damping term or its default damping coefficient caused exactly two failures, one in each precision with that pole moving.

## Precision report tests

The [formatting test](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L13-L36) supplies the signed difference itself. At `91ab1c4`, reversing the subtraction in `PrintPrecisionComparison` passed all 109 Release tests while reversing all three signs in `--analyse`. A trial caught this by running the whole report through [RunConsole](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs#L72-L92) and comparing it with separate simulations.

**Regression tests added on 30 December 2026.** [MeasurePrecisionDifference](../src/CartPoleConsole/PaperAnalysis.cs#L176-L205) now returns both values to the caller. The [three tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L38-L77) call it directly to avoid running the [older endpoint search](experiments.md#why-the-older-search-differs). For each of Euler, Heun and RK4, they run the named integrator separately through the [single-pole recorder](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) in each precision.

For the [7 December 2026 paper, Table 4 and §6.4](experiments.md#precision-comparison), pair samples by step index because `float` and `double` round 0.001 s differently. Compare the maximum absolute pole-angle difference over release and all 15,000 step ends and the signed difference at 15 s, single minus double. Including release made no difference to these maxima. Both quantities in radians matched exactly on the same machine and runtime.

All three tests failed in each of two Release copies. One reversed the subtraction. The other replaced the running maximum with the final absolute difference.

## Projects and verification

- After adding both sets of tests, the Windows Debug and Release builds had no warnings. All 111 physics, console and sampler tests and six WinForms tests passed in each configuration. The complete Release output of `--table5` and `--analyse` matched `3ad1666` line for line, including the [three adjacent failures](experiments.md#table-5) and the [precision comparison](experiments.md#precision-comparison).
- The seven new Release cases also passed in separate runs with `DOTNET_EnableHWIntrinsic=0` and `DOTNET_TieredCompilation=0` on .NET 10.0.16 and with `DOTNET_ROLL_FORWARD=LatestMajor` on .NET 11.0.1. Each precision test compares simulations within one process.
- At `91ab1c4` both Debug and Release built without warnings under the repository settings. All 104 physics, console and sampler tests and five WinForms tests passed in each configuration. The [XML documentation build](map.md) passed. The [known test runner notice](code-review.md#project-settings) persisted. With the optional `latest-recommended` analyzers, the 15 warnings concerned public parameter names, protected fields, intentional array copies and disposal in two test fixtures.
- [CartPolePhysics](../src/CartPolePhysics/CartPolePhysics.csproj) was the only package produced by `dotnet pack src/CartPolePhysics.sln -c Release`. The package restored in an isolated local consumer and its DLL matched the Release build byte for byte. The default package has version `1.0.0`, description `Package Description` and no readme. If distributing through NuGet, supply the metadata and choose a distinct version for the [breaking API changes](../README.md#cartpolephysics). No package was published.
- The [console commands](../AGENTS.md#checks-from-the-repository-root) reproduced the [Table 5 results](experiments.md#table-5) for the 7 December 2026 paper, §6.2. With the [Table 4 inputs](experiments.md#common-inputs), all three passing counts and adjacent failures agreed with the recorded peak errors at candidate step ends to the digits shown, using the strict 0.01 rad limit. The [endpoint search](experiments.md#why-the-older-search-differs) and [§6.4 precision comparison](experiments.md#precision-comparison) also matched. In a [fresh directory](plots.md#reproduce-the-figures), all six CSVs matched after normalising line endings and both PNGs matched byte for byte.

### Independent dynamics check

For [§5 (48)–(51) and §6.3 of the 7 December 2026 paper](map.md#paper-and-review-records), use the [alternating-force inputs](physics.md#sharing-the-derivative-calculation) with each of the 12 combinations of pole count, precision and integrator. At the start of each 0.001 s step through 2 s, take the library's state and the supplied parameters rounded to the model precision. Solve the coupled equations in double precision by Gaussian elimination, with `a` the cart acceleration and `αᵢ` each pole's angular acceleration.

```text
m_tot a + Σ(mᵢ rᵢ cos θᵢ αᵢ) = f − b_c v + Σ(mᵢ rᵢ ωᵢ² sin θᵢ)
mᵢ rᵢ cos θᵢ a + (mᵢ rᵢ² + mᵢ (2rᵢ)² / 12) αᵢ = mᵢ g rᵢ sin θᵢ − b_pᵢ ωᵢ
```

Check the accelerations, then use this solve at every stage to calculate the expected state one step later. The local checks passed with the project reference on .NET 10.0.16 and the packaged DLL on .NET 10.0.16 and 11.0.1. Absolute tolerances for accelerations (m/s² and rad/s²) were 10⁻⁵ for `float` and 10⁻¹¹ for `double`. For each step-end [state component in its own units](terminology.md#state) they were 10⁻⁶ and 10⁻¹² respectively. Restarting the comparison at each step tests the implementation and gives no bound on accumulated trajectory error.
