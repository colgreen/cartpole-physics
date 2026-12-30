# Data and graphs

## Reproduce the figures

[Program.Main](../src/CartPoleConsole/Program.cs) generates six double-precision single-pole CSVs with the [Table 4 inputs](experiments.md#common-inputs). Supply one output directory or omit it to write in the current directory. **Existing files of the same name are overwritten.** The R scripts change to their own directory and write PNGs there too.

Pass `--help`, `--table5` or `--analyse` alone for help or a report. [Argument checks](code-review.md#console-arguments-and-output) reject extra arguments, unknown switches and blank paths before export. Use `./--example` for a directory starting with a dash.

From the repository root, run the copies in a fresh directory under `tmp/`. Check the exit code before plotting because a [failed export can replace some files and leave others unchanged](review-91ab1c4.md#partial-csv-exports). This PowerShell example requires Rscript on the path, ggplot2 and Cairo support.

```powershell
$dir = "tmp/figures-$([guid]::NewGuid())"
dotnet run --project src/CartPoleConsole -c Release -- $dir
if ($LASTEXITCODE -ne 0) { throw 'CSV generation failed.' }
Copy-Item -Path r-ggplot2/*.R -Destination $dir -ErrorAction Stop
Rscript --vanilla "$dir/ggplot-script-euler.R"
Rscript --vanilla "$dir/ggplot-script-euler-vs-RK4.R"
$plots = @(Get-ChildItem -LiteralPath $dir -File -Filter '*.png' -Name)
if ($plots.Count -ne 2 -or $plots -cnotcontains 'eulers-method.png' -or $plots -cnotcontains 'euler-vs-RK4.png') {
    throw "Unexpected plot filenames in $dir"
}
```

In [Program.cs](../src/CartPoleConsole/Program.cs), `CsvMethod` selects the integrator and supplies the method name in the filename. The R scripts expect `RK1` for forward Euler and `RK4` for fourth-order Runge–Kutta.

The [one-pole recorder](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) streams `time,theta` in seconds and radians. For these six files, [Program](../src/CartPoleConsole/Program.cs) selects `useFigureTimeFormat: true` to keep three decimal places for time. Angles use round-trip formatting. Both columns use a decimal point. Sample zero records the release. Sample `i` follows `i` zero-force updates at time `i × Tau`. All three step sizes divide 15 s evenly.

| Step | Samples per file, including both ends | Euler (RK1) | RK4 |
| --- | ---: | --- | --- |
| 0.001 s | 15,001 | [CSV](../r-ggplot2/theta-RK1-tau0_001.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_001.csv) |
| 0.005 s | 3,001 | [CSV](../r-ggplot2/theta-RK1-tau0_005.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_005.csv) |
| 0.01 s | 1,501 | [CSV](../r-ggplot2/theta-RK1-tau0_01.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_01.csv) |

- [Figure 5](../r-ggplot2/eulers-method.png) uses [all three Euler series](../r-ggplot2/ggplot-script-euler.R). See the [energy check](experiments.md#energy-in-figure-5) for the growing swings.
- [Figure 6](../r-ggplot2/euler-vs-RK4.png) uses [Euler and RK4 at 0.001 s](../r-ggplot2/ggplot-script-euler-vs-RK4.R). Neither script plots the two coarser RK4 runs. §6.2 describes their agreement at plot resolution.

The [paper source](map.md#paper-and-review-records) and Git use `euler-vs-RK4.png` with a lowercase `e`. The check above compares the generated names case-sensitively even on Windows, where looking up a path can hide a capitalisation error.

On 30 December 2026 the [Windows Release checks](summary.md#current-position) on .NET 10.0.16 reproduced all six filenames and CSVs from `d725f79` byte for byte. The tracked CSVs use LF and matched after normalising Windows line endings. R 4.1.2 and ggplot2 3.3.5 with Cairo reproduced both tracked PNGs byte for byte. An earlier comparison also matched their SHA-256 hashes to the images in the [website checkout](map.md#paper-and-review-records). Fonts and graphics libraries can affect rendering, so check the series separately if the PNGs differ.

### Console sampling options

The [one-pole](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) and [two-pole](../src/CartPoleConsole/DoublePole/CartDoublePoleSimulator.cs) recorders each support `float` and `double`. They yield one snapshot at a time, including cart position, cart velocity and the pole angles. `WriteCsv(writer)` runs the model and writes each row directly. Two poles use `time,x,theta1,theta2` (s, m, rad, rad). The caller owns the writer.

The default CSV format uses invariant, round-trip numbers for all columns, including [time](code-review.md#recorder-limits). Reading a timestamp in the same precision recovers `sample.Time`. Adjacent times can still coincide if the model’s precision cannot distinguish them, for example when a large `float` step index rounds to the same value as the previous one.

The recorders [check the inputs](../src/CartPoleConsole/SimulationSampling.cs) at construction, before sampling or writing a header. The timestep must be finite and positive. The duration must be finite and nonnegative. The rounded step count must fit in an `int` and the final sample time must be finite. A zero duration gives just the release. These [limits](code-review.md#recorder-limits) apply only to recording.

Enumerating `Run()` advances the supplied model from its current state. For a repeat from the same release, create a fresh instance. To reuse the same samples, take `Run().ToArray()` once. The step count is `Round(durationSecs / Tau)` in the model’s precision, with ties going to the even count. The final time can differ from the requested duration. The recorder yields the release separately. Each iteration `i` with `0 ≤ i < steps` performs one update and samples at `(i + 1) × Tau`. This avoids accumulating rounding error in time and [keeps the loop counter in range](code-review.md#recorder-limits) even at `int.MaxValue` steps.

Colin chose to keep the [three additional examples](../src/CartPoleConsole/SimulationExamples.cs) on 30 December 2026. Each starts from rest at the origin and runs for 15 s with zero force and the default parameters. These are code examples. The command line still generates only the six files above. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) uses the physics classes directly.

| Example | Method and step | Initial angles (rad) |
| --- | --- | --- |
| One pole, `float` | RK4, 1/6 s | π/2 |
| Two poles, `double` | RK4, 1/16 s | π, π |
| Two poles, `float` | Heun, 0.01 s | π/2, π |

The first two retain the earlier setups. The two-pole `float` recorder had no example setup, so it uses the [WinForms release](#winforms-graph) and step in single precision. The [console tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) use a decimal-comma culture, check filenames, compare every CSV row with a separate run of the named method and read back submillisecond times. They also check that reading part of a sequence advances only that far.

## WinForms graph

[Form1.Init](../src/CartPoleWinForms/Form1.cs) plots the samples from [GraphSimulation.Run](../src/CartPoleWinForms/GraphSimulation.cs) with ZedGraph. This local demonstration uses [two-pole Heun](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK2.cs) in double precision with default parameters, zero force, a 0.01 s step and initial state `[0, 0, π/2, 0, π, 0]`. The model follows [§5, equations (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). The paper figures use a separate simulation.

The standard `#region` around `InitializeComponent` in [Form1.Designer.cs](../src/CartPoleWinForms/Form1.Designer.cs) is intentional. The console examples use separate files without regions.

**Sample times.** Each curve has 1,501 points. Sample zero preserves the release. Sample `i` copies the state after `i` updates at `i × Tau` seconds, so the last point is at 15 s. The old loop overwrote the release and labelled each updated state one step early.

The [xUnit test](../src/CartPolePhysics.Tests/GraphSimulationTests.cs) compiles the same sampler without Windows Forms. It checks release, the first pole angle of π/2 + 0.000735 rad at 0.01 s (absolute tolerance 10⁻¹² rad), and the 15 s endpoint. It checks every time against `i / 100` within 10⁻¹² s and all four values exactly against a separate run of the same integrator. This tests sampling and state selection, leaving the accuracy of the integrator to other checks.

**Curves and scales.** The [Windows app](../README.md#cartpolewinforms) groups the [state variables](terminology.md#state) by unit. One panel shows both pole angles (slots 2 and 4, rad), one shows cart position (slot 0, m) and one shows cart velocity (slot 1, m/s). ZedGraph fits the vertical scales independently. Time zoom and pan are linked. `AlignTimeAxes` reserves the widest axis labels across all panels so changes in decimal places do not shift one plot sideways.

On 29 December 2026 the user chose to keep cart velocity and correct the README. The [first README](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/README.md#cartpolewinforms) described pole angular velocity. At that revision the [form](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPoleWinForms/Form1.cs) already plotted [cart velocity](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPolePhysics/Double/CartSinglePolePhysics.cs), then in slot 2. The index change in `358fb9f` and the two-pole change in `b91d681` retained that quantity. The original intent is uncertain.

**Checking the display.** The [Windows tests](../src/CartPoleWinForms.Tests/GraphScaleTests.cs) construct `Form1` offscreen. They check every curve against the same simulation and tolerances as the sampler test, verify labels and axis limits, and compare both plot edges to within one pixel after resizing, rectangle zoom and undo. Run both [test projects](../AGENTS.md#checks-from-the-repository-root) when changing the graph.

Local Windows Release checks on 29 December 2026 gave these results for the 1,501 samples per curve above. The old limits are from `cf00313`, after the timing fix. Cart velocity then shared the pole angle axis.

| Series | Measured range | Old limits | Samples clipped before | Samples clipped now |
| --- | --- | --- | ---: | ---: |
| Cart position | −0.02947 to 0.08683 m | 0 to 0.025 m | 1,268 | 0 |
| Cart velocity | −0.25043 to 0.24681 m/s | 1 to 5 rad | 1,501 | 0 |

Both angles also fit their scale. In a separate offscreen check at 96 DPI, the traces fit at seven window sizes, including the minimum client area of 480 × 350 pixels. Smaller windows left too little space for the velocity labels. Zooming and panning from each panel kept the time ranges identical and the plot edges aligned within one pixel. Undoing these operations restored the full 0–15 s interval.

**Rectangle zoom.** The earlier check did not record the zoom gesture. On 30 December a shallow drag shifted one panel by about eight pixels even though the time limits agreed. [The fix and verification](review-91ab1c4.md#rectangle-zoom) cover both ZedGraph events. Each pane's `AxisChangeEvent` lets the form measure the new tick labels after a drag. The control's `ZoomEvent` also covers undo.
