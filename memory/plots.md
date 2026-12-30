# Data and graphs

## Reproduce the figures

**Use a fresh directory and check the exit code before plotting.** The console overwrites matching CSVs one at a time. A [partial export](#partial-csv-exports) can mix runs. Each R script writes a PNG in its own directory, so run copies to protect the [tracked evidence](../r-ggplot2/).

Run from the repository root in PowerShell with ggplot2 and Cairo support. If `Rscript` is missing from `PATH`, use the full path to `Rscript.exe` in the first line.

```powershell
$rscript = 'Rscript'
$dir = "tmp/figures-$([guid]::NewGuid())"
dotnet run --project src/CartPoleConsole -c Release -- $dir
if ($LASTEXITCODE -ne 0) { throw 'CSV generation failed.' }
Copy-Item -Path r-ggplot2/*.R -Destination $dir -ErrorAction Stop
foreach ($script in 'ggplot-script-euler.R', 'ggplot-script-euler-vs-RK4.R') {
    & $rscript --vanilla "$dir/$script"
    if ($LASTEXITCODE -ne 0) { throw "Plotting failed in $script" }
}
$plots = @(Get-ChildItem -LiteralPath $dir -File -Filter '*.png' -Name)
if ($plots.Count -ne 2 -or $plots -cnotcontains 'eulers-method.png' -or $plots -cnotcontains 'euler-vs-RK4.png') {
    throw "Unexpected plot filenames in $dir"
}
```

[Program.Main](../src/CartPoleConsole/Program.cs) generates six single-pole CSVs in double precision with the [Table 4 inputs](experiments.md#common-inputs). With no argument it writes in the current directory. Use `./` before a directory name that starts with a dash, as in `./--example`. Run each [report command](../README.md#cartpoleconsole) on its own.

The R scripts expect the `CsvMethod` labels `RK1` for Euler and `RK4` for classical Runge–Kutta. The [recorder](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) writes `time,theta` with decimal points. Only the paper files use `useFigureTimeFormat: true`, giving three decimal places for time (s) and round-trip angles (rad). Samples include release and [every step end](#sample-times) through 15 s.

| Step | Samples per file, including both ends | Euler (RK1) | RK4 |
| --- | ---: | --- | --- |
| 0.001 s | 15,001 | [CSV](../r-ggplot2/theta-RK1-tau0_001.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_001.csv) |
| 0.005 s | 3,001 | [CSV](../r-ggplot2/theta-RK1-tau0_005.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_005.csv) |
| 0.01 s | 1,501 | [CSV](../r-ggplot2/theta-RK1-tau0_01.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_01.csv) |

- [Figure 5](../r-ggplot2/eulers-method.png) uses [all three Euler series](../r-ggplot2/ggplot-script-euler.R). See the [energy check](experiments.md#energy-in-figure-5) for the growing swings.
- [Figure 6](../r-ggplot2/euler-vs-RK4.png) uses [Euler and RK4 at 0.001 s](../r-ggplot2/ggplot-script-euler-vs-RK4.R). Neither script plots the two coarser RK4 runs. §6.2 describes their agreement at plot resolution.

The [paper source](map.md#paper-and-review-records) and Git use `euler-vs-RK4.png` with a lowercase `e`. The check above compares the generated names case-sensitively even on Windows, where looking up a path can hide a capitalisation error.

### Compare with the tracked files

To check a reproduction, keep `$dir` from the commands above. Compare each file with its tracked counterpart, ignoring only CRLF versus LF in the CSVs.

```powershell
foreach ($pattern in '*.csv', '*.png') {
    $expected = @(Get-ChildItem -LiteralPath r-ggplot2 -File -Filter $pattern -Name)
    $actual = @(Get-ChildItem -LiteralPath $dir -File -Filter $pattern -Name)
    if ($expected.Count -ne $actual.Count) { throw "Unexpected number of $pattern files in $dir" }
    foreach ($name in $expected) {
        if ($actual -cnotcontains $name) { throw "Missing $name in $dir" }
        git diff --no-index --quiet --ignore-cr-at-eol -- "r-ggplot2/$name" "$dir/$name"
        if ($LASTEXITCODE -ne 0) { throw "Check $name in $dir" }
    }
}
```

On Windows, Git may warn that CRLF will be replaced by LF during this comparison. The command leaves both files untouched. If the PNGs differ, check the CSVs first. Fonts and graphics libraries can affect rendering.

On 30 December 2026 at `0ca4da5` (Windows x64, Release, .NET 10.0.16), all six CSVs matched after normalising line endings. R 4.1.2 and ggplot2 3.3.5 with Cairo produced both PNGs byte for byte as tracked here and in the [website checkout](map.md#paper-and-review-records). The earlier [streaming recorder change](map.md#earlier-commit-references) at `26c62d3` also preserved all six filenames and the Windows CSV bytes from `d725f79`.

### Partial CSV exports

[GenerateFigureData](../src/CartPoleConsole/Program.cs#L67-L95) writes all three Euler files before starting RK4. If an export fails, a directory can still contain all six filenames and [Figure 6](../r-ggplot2/ggplot-script-euler-vs-RK4.R) can combine data from different runs. **Retry in a fresh directory and check the exit code.**

To reproduce the failure on Windows at `91ab1c4`, put `sentinel` in all six files in a scratch directory. Lock `theta-RK4-tau0_001.csv` with `FileShare.None` and run the Release console with that directory as its sole argument. It replaced the three Euler files, then exited nonzero with an unhandled `IOException`. All three RK4 files retained their old contents. The [command tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) cover invalid arguments and successful overwrites but miss this failure.

**Deferred on 30 December 2026.** Colin preferred to keep the exporter simple for this rare case. The files are easy to regenerate and the [plotting workflow](#reproduce-the-figures) stops on error. Opening all files before truncation would catch the lock but leave mid-write failures possible. Staging and rollback add complexity. If revisited, check that a locked fourth file leaves all six originals intact and a retry replaces them all.

## Console sampling options

The [one-pole](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) and [two-pole](../src/CartPoleConsole/DoublePole/CartDoublePoleSimulator.cs) recorders support `float` and `double`. `Run()` yields snapshots of time, cart position, cart velocity and pole angles. `WriteCsv(writer)` runs the model and writes a subset to the caller’s writer.

**Each enumeration starts its clock at zero and advances the model from its current state.** Create a fresh model to repeat the release. To reuse the samples, take `Run().ToArray()` once.

| Model | CSV header | Units in order |
| --- | --- | --- |
| One pole | `time,theta` | s, rad |
| Two poles | `time,x,theta1,theta2` | s, m, rad, rad |

### Sample times

The recorders [check inputs](../src/CartPoleConsole/SimulationSampling.cs) at construction, before writing a header. The timestep must be finite and positive, the duration finite and nonnegative. The rounded step count must fit in an `int` and the final time must be finite. These [limits](code-review.md#recorder-limits) apply only to recording.

The step count is `Round(durationSecs / Tau)` in the model’s precision, with ties going to the even count. The last time can differ from the requested duration. A zero count gives just the release. Sample `i` follows `i` zero-force updates at `i × Tau` seconds. Multiplying by the index avoids accumulating rounding error.

By default all CSV columns use invariant, round-trip numbers. Reading a timestamp in the same precision recovers `sample.Time`. Adjacent times can still coincide, for example when a large `float` step index rounds to the same value as the previous one.

### Recorder examples

Within `CartPoleConsole`, use the internal `SimulationExamples` class to read samples as the simulation runs.

```csharp
foreach(var sample in SimulationExamples.DoublePoleSinglePrecision().Run())
    Console.WriteLine($"{sample.Time} s, {sample.CartVelocity} m/s");
```

Colin chose to keep these [three code examples](../src/CartPoleConsole/SimulationExamples.cs) on 30 December 2026. Each starts from rest at the origin and runs for 15 s with zero force and default parameters. The command line exports only the six figure files. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) uses the physics classes directly.

| Example | Method and step | Initial angles (rad) |
| --- | --- | --- |
| One pole, `float` | RK4, 1/6 s | π/2 |
| Two poles, `double` | RK4, 1/16 s | π, π |
| Two poles, `float` | Heun, 0.01 s | π/2, π |

The first two retain the earlier setups. The two-pole `float` recorder had no example setup, so it uses the [WinForms release](#winforms-graph) and step in single precision. The [console tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) use a decimal-comma culture, check filenames, compare every CSV row with a separate run of the named method and read back submillisecond times. They also check that reading part of a sequence advances only that far.

## WinForms graph

[Form1.Init](../src/CartPoleWinForms/Form1.cs) plots the samples from [GraphSimulation.Run](../src/CartPoleWinForms/GraphSimulation.cs) with ZedGraph. This local demonstration uses [two-pole Heun](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK2.cs) in double precision with default parameters, zero force, a 0.01 s step and initial state `[0, 0, π/2, 0, π, 0]`. The model follows [§5, equations (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). The paper figures use a separate simulation.

The standard `#region` around `InitializeComponent` in [Form1.Designer.cs](../src/CartPoleWinForms/Form1.Designer.cs) is intentional. The console examples use separate files without regions.

### Graph samples

Each curve has 1,501 points. Sample zero preserves the release. Sample `i` copies the state after `i` updates at `i × Tau` seconds, ending at 15 s. Before [`cf00313`](map.md#earlier-commit-references) the loop overwrote the release and labelled every update one step early.

The [xUnit test](../src/CartPolePhysics.Tests/GraphSimulationTests.cs) compiles the same sampler without Windows Forms. It checks release, the first pole angle of π/2 + 0.000735 rad at 0.01 s (absolute tolerance 10⁻¹² rad), and the 15 s endpoint. It checks every time against `i / 100` within 10⁻¹² s and all four values exactly against a separate run of the same integrator. This tests sampling and state selection, leaving the accuracy of the integrator to other checks.

### Curves and scales

The [Windows app](../README.md#cartpolewinforms) gives each unit its own scale and panel. The panels show [both pole angles](terminology.md#state) (slots 2 and 4, rad), cart position (slot 0, m) and cart velocity (slot 1, m/s). A single plot with three vertical axes showed the full ranges but made cart position hard to distinguish from the first pole angle. The panels share time zoom and pan.

On 29 December 2026 Colin chose to keep cart velocity and correct the README. The [first README](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/README.md#cartpolewinforms) described pole angular velocity. At that revision the [form](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPoleWinForms/Form1.cs) already plotted [cart velocity](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPolePhysics/Double/CartSinglePolePhysics.cs), then in slot 2. The index change in `358fb9f` and the two-pole change in `b91d681` retained that quantity. The original intent is uncertain.

### Display checks

The [offscreen Windows tests](../src/CartPoleWinForms.Tests/GraphScaleTests.cs) check every point against the same simulation and tolerances as the [sampler test](#graph-samples), verify labels and limits, and compare both plot edges to within one pixel after resizing, rectangle zoom and undo. Run [both test projects](../AGENTS.md#checks-from-the-repository-root) after changing the graph.

At `cf00313` fixed limits clipped most cart positions and every velocity sample in the [WinForms run](#winforms-graph). Separate scales showed all samples on 29 December 2026. At 96 DPI, windows below the 480 × 350 px minimum client size left too little room for velocity labels.

### Rectangle zoom

[ZedGraph 5.2.1](https://www.nuget.org/packages/ZedGraph/5.2.1) synchronises time ranges with [`IsSynchronizeXAxes`](https://zedgraph.github.io/v5.2/api/ZedGraph.ZedGraphControl.html#ZedGraph_ZedGraphControl_IsSynchronizeXAxes). To align the plot edges, [`AlignTimeAxes`](../src/CartPoleWinForms/Form1.cs#L91-L110) also reserves space for the widest tick labels across all panels.

**Keep [both event handlers](../src/CartPoleWinForms/Form1.cs#L47-L59).** On .NET 11.0.1 a shallow drag raised [`ZoomEvent`](https://zedgraph.github.io/v5.2/api/ZedGraph.ZedGraphControl.html#ZedGraph_ZedGraphControl_ZoomEvent) with the old `f2` labels, then [`AxisChangeEvent`](https://zedgraph.github.io/v5.2/api/ZedGraph.GraphPane.html#ZedGraph_GraphPane_AxisChangeEvent) with the wider `f3` labels. Wheel zoom reversed the order. Undo raised only `ZoomEvent`.

The 29 December check found the panels aligned after zoom and pan but recorded no gesture. On 30 December at `91ab1c4`, wheel zoom and pan passed while a [100 × 9 px drag in the position panel](../src/CartPoleWinForms.Tests/GraphScaleTests.cs#L86-L133) gave an 8.02 px mismatch at 800 × 450 px. After `3ad1666` the panels stayed within one pixel through repaint and undo at all four sizes tested (Windows Release, .NET 10.0.16, 96 DPI).
