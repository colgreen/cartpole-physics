# Data and graphs

## Reproduce the figures

[Program.Main](../src/CartPoleConsole/Program.cs) generates six double-precision single-pole CSVs with the [Table 4 inputs](experiments.md#common-inputs). Only `--table5` and `--analyse` select analysis modes. Any other first argument is an output directory. With no argument the program writes in the current directory. **Existing files of the same name are overwritten.** The R scripts change to their own directory and write PNGs there too.

From the repository root, run the copies in a fresh directory under `tmp/`. This PowerShell example requires Rscript on the path, ggplot2 and Cairo support.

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

The [recorder](../src/CartPoleConsole/SinglePole/DoublePrecision/CartSinglePoleSimulator.cs) saves the initial state at zero, then updates with zero force, increments time and records each result. It allocates `Round(duration / Tau) + 1` samples. All three step sizes divide 15 s evenly. Other durations can round to a different end time.

The [console CSV export](../README.md#cartpoleconsole) writes only `time,theta` in seconds and radians. It uses invariant formatting with three decimal places for time and round-trip formatting for angle. The console offers no switch to select the other simulators.

| Step | Samples per file, including both ends | Euler (RK1) | RK4 |
| --- | ---: | --- | --- |
| 0.001 s | 15,001 | [CSV](../r-ggplot2/theta-RK1-tau0_001.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_001.csv) |
| 0.005 s | 3,001 | [CSV](../r-ggplot2/theta-RK1-tau0_005.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_005.csv) |
| 0.01 s | 1,501 | [CSV](../r-ggplot2/theta-RK1-tau0_01.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_01.csv) |

- [Figure 5](../r-ggplot2/eulers-method.png) uses [all three Euler series](../r-ggplot2/ggplot-script-euler.R). See the [energy check](experiments.md#energy-in-figure-5) for the growing swings.
- [Figure 6](../r-ggplot2/euler-vs-RK4.png) uses [Euler and RK4 at 0.001 s](../r-ggplot2/ggplot-script-euler-vs-RK4.R). Neither script plots the two coarser RK4 runs. §6.2 describes their agreement at plot resolution.

The [paper source](map.md#paper-and-review-records) and Git use `euler-vs-RK4.png` with a lowercase `e`. The check above compares the generated names case-sensitively even on Windows, where looking up a path can hide a capitalisation error.

In the [Windows Release checks](summary.md#current-position), all six CSVs matched line by line, ignoring line endings. R 4.1.2 and ggplot2 3.3.5 with Cairo reproduced both PNGs byte for byte. Their SHA-256 hashes also matched the images in the [website checkout](map.md#paper-and-review-records). Fonts and graphics libraries can affect rendering, so check the series separately if the PNGs differ.

### Console sampling options

The four console recorders still select their precision explicitly. Only the one-pole double-precision recorder is reachable from [Main](../src/CartPoleConsole/Program.cs). It fills position and velocity arrays that the CSV writer never reads. The other three recorders and the extra `InitSim_*` and `Save` methods have no path from the command line. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) calls the physics classes directly, including for the float comparison.

A disposable Windows Release trial used one method choice for both the filename and the integrator. It wrote each row directly, using `step * physics.Tau` as in the [graph sampler](../src/CartPoleWinForms/GraphSimulation.cs), preserving the release and the formats above. All six names and file contents matched the console output byte for byte and the tracked CSVs after line-ending normalisation. This covers the six runs above. Whether to keep the unused recorders as examples is open.

## WinForms graph

[Form1.Init](../src/CartPoleWinForms/Form1.cs) plots the samples from [GraphSimulation.Run](../src/CartPoleWinForms/GraphSimulation.cs) with ZedGraph. This local demonstration uses [two-pole Heun](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK2.cs) in double precision with default parameters, zero force, a 0.01 s step and initial state `[0, 0, π/2, 0, π, 0]`. The model follows [§5, equations (50)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records). The paper figures use a separate simulation.

**Sample times.** Each curve has 1,501 points. Sample zero preserves the release. Sample `i` copies the state after `i` updates at `i × Tau` seconds, so the last point is at 15 s. The old loop overwrote the release and labelled each updated state one step early.

The [xUnit test](../src/CartPolePhysics.Tests/GraphSimulationTests.cs) compiles the same sampler without Windows Forms. It checks release, the first pole angle of π/2 + 0.000735 rad at 0.01 s (absolute tolerance 10⁻¹² rad), and the 15 s endpoint. It checks every time against `i / 100` within 10⁻¹² s and all four values exactly against a separate run of the same integrator. This tests sampling and state selection, leaving the accuracy of the integrator to other checks.

**Curves and scales.** The [Windows app](../README.md#cartpolewinforms) groups the [state variables](terminology.md#state) by unit. One panel shows both pole angles (slots 2 and 4, rad), one shows cart position (slot 0, m) and one shows cart velocity (slot 1, m/s). ZedGraph fits the vertical scales independently. Time zoom and pan are linked. `AlignTimeAxes` reserves the widest axis labels across all panels so changes in decimal places do not shift one plot sideways.

On 29 December 2026 the user chose to keep cart velocity and correct the README. The [first README](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/README.md#cartpolewinforms) described pole angular velocity. At that revision the [form](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPoleWinForms/Form1.cs) already plotted [cart velocity](https://github.com/colgreen/cartpole-physics/blob/76bd573488c91fd004aa3705040b485e135e6bb9/CartPolePhysics/Double/CartSinglePolePhysics.cs), then in slot 2. The index change in `358fb9f` and the two-pole change in `b91d681` retained that quantity. The original intent is uncertain.

**Checking the display.** The [Windows tests](../src/CartPoleWinForms.Tests/GraphScaleTests.cs) construct `Form1` offscreen. They check every curve against the same simulation and tolerances as the sampler test, verify labels and axis limits, and compare plot edges to within one pixel after resizing. Run both [test projects](../AGENTS.md#checks-from-the-repository-root) when changing the graph.

Local Windows Release checks on 29 December 2026 gave these results for the 1,501 samples per curve above. The old limits are from `cf00313`, after the timing fix. Cart velocity then shared the pole angle axis.

| Series | Measured range | Old limits | Samples clipped before | Samples clipped now |
| --- | --- | --- | ---: | ---: |
| Cart position | −0.02947 to 0.08683 m | 0 to 0.025 m | 1,268 | 0 |
| Cart velocity | −0.25043 to 0.24681 m/s | 1 to 5 rad | 1,501 | 0 |

Both angles also fit their scale. In a separate offscreen check at 96 DPI, the traces fit at seven window sizes, including the minimum client area of 480 × 350 pixels. Smaller windows left too little space for the velocity labels. Zooming and panning from each panel kept the time ranges identical and the plot edges aligned within one pixel. Undoing these operations restored the full 0–15 s interval.
