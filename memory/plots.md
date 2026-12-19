# Data and graphs

## Reproduce the figures

[Program.Main](../src/CartPoleConsole/Program.cs) generates six double-precision single-pole CSVs with the [Table 4 inputs](experiments.md#common-inputs). Only `--table5` and `--analyse` select analysis modes. Any other first argument is an output directory. With no argument the program writes in the current directory. **Existing files of the same name are overwritten.** The R scripts change to their own directory and write PNGs there too.

From the repository root, use a fresh output directory and copy the scripts into it. This PowerShell example assumes Rscript is on the path, ggplot2 is installed and Cairo support is available.

```powershell
dotnet run --project src/CartPoleConsole -c Release -- tmp/figures
Copy-Item -Path r-ggplot2/*.R -Destination tmp/figures
Rscript --vanilla tmp/figures/ggplot-script-euler.R
Rscript --vanilla tmp/figures/ggplot-script-euler-vs-RK4.R
```

The [recorder](../src/CartPoleConsole/SinglePole/DoublePrecision/CartSinglePoleSimulator.cs) saves the initial state at zero, then updates with zero force, increments time and records each result. It allocates `Round(duration / Tau) + 1` samples. All three step sizes divide 15 s evenly. Other durations can round to a different end time.

The [README](../README.md#cartpoleconsole) describes model state output. The active writer exports only `time,theta` in seconds and radians using invariant formatting, three decimals for time and round-trip formatting for angle. The other simulator classes, including the [two-pole recorder](../src/CartPoleConsole/DoublePole/DoublePrecision/CartDoublePoleSimulator.cs), do not add selectable CLI modes.

| Step | Samples per file, including both ends | Euler (RK1) | RK4 |
| --- | ---: | --- | --- |
| 0.001 s | 15,001 | [CSV](../r-ggplot2/theta-RK1-tau0_001.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_001.csv) |
| 0.005 s | 3,001 | [CSV](../r-ggplot2/theta-RK1-tau0_005.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_005.csv) |
| 0.01 s | 1,501 | [CSV](../r-ggplot2/theta-RK1-tau0_01.csv) | [CSV](../r-ggplot2/theta-RK4-tau0_01.csv) |

- [Figure 5](../r-ggplot2/eulers-method.png) uses [all three Euler series](../r-ggplot2/ggplot-script-euler.R). See the [energy check](experiments.md#energy-in-figure-5) for the growing swings.
- [Figure 6](../r-ggplot2/euler-vs-RK4.png) uses [Euler and RK4 at 0.001 s](../r-ggplot2/ggplot-script-euler-vs-RK4.R). Neither script plots the two coarser RK4 runs. §6.2 describes their agreement at plot resolution.
- The second script writes `Euler-vs-RK4.png`. Git and the [paper source](map.md#paper-and-review-records) use `euler-vs-RK4.png`. On a case-sensitive filesystem, running the script can leave the tracked image unchanged and create a second file. Compare the generated file by its actual name.

On 19 December 2026 all six CSVs matched the tracked lines, ignoring line endings. R 4.1.2 and ggplot2 3.3.5 on Windows reproduced both PNGs byte for byte. Their SHA-256 hashes also matched the images in the website checkout. Rendering can depend on fonts and graphics libraries. Check the series separately if the PNGs differ.

## WinForms graph

[CartPoleWinForms](../src/CartPoleWinForms/CartPoleWinForms.csproj) uses ZedGraph on Windows. [Form1.Init](../src/CartPoleWinForms/Form1.cs) runs [two-pole Heun](../src/CartPolePhysics/DoublePole/DoublePrecision/CartDoublePolePhysicsRK2.cs) in double precision with default parameters, zero force, a 0.01 s step and initial state `[0, 0, π/2, 0, π, 0]`. This path is independent of the paper figures.

**Sample times.** `RunSimulation` writes the initial state into slot zero. The loop starts at zero, calls `Update`, then overwrites that slot before advancing the time. The 1,500 labels run from 0 to 14.99 s for states from 0.01 to 15 s. At label zero, the first angle was π/2 + 0.000735 rad. The [console recorder](../src/CartPoleConsole/DoublePole/DoublePrecision/CartDoublePoleSimulator.cs) preserves the initial value and would include 1,501 points for the same setup.

**Curves and scales.** The [README](../README.md#cartpolewinforms) describes pole angle, cart position and pole angular velocity. The form adds both angles, cart position and `xv` from `State[1]`, which is cart velocity. The [angular velocities](terminology.md#state) are in slots 3 and 5. Only position uses the right axis.

At setup we called `RunSimulation` with the inputs above and compared the arrays with the limits in `Init`. The check covered data and configured scales without opening a window.

| Series | Measured interval | Configured axis | Samples outside limits |
| --- | --- | --- | ---: |
| Cart position | −0.02947 to 0.08683 m | Right, 0 to 0.025 m | 1,268 of 1,500 |
| Cart velocity | −0.25043 to 0.24681 m/s | Left, 1 to 5 rad | 1,500 of 1,500 |

A missing curve at these scales cannot establish that the cart stayed still. For timing or magnitude checks, inspect the state after a known number of updates. Which velocities the demonstration should display remains open.
