# cartpole-physics

This C# library simulates a cart with one or two independently hinged poles. It accompanies [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html).

## Repository Overview

- [src/](src/) contains the .NET 10 library, console app, Windows Forms app and tests.
- [r-ggplot2/](r-ggplot2/) contains the CSV data, R scripts and plots for the paper.
- The [project summary](memory/summary.md) maps the equations to the code and tests. It also explains how to check the paper's results.

## Source Code Overview

### CartPolePhysics

Under [CartPolePhysics](src/CartPolePhysics/), the first folder selects the number of poles and the second selects the arithmetic precision. The namespace follows the same pattern. For example, `CartPolePhysics.DoublePole.SinglePrecision` uses `float` for a two-pole model.

| Source folder | `State` array | `state` parameter of `CalcAccelerations` |
| --- | --- | --- |
| [`SinglePole/DoublePrecision`](src/CartPolePhysics/SinglePole/DoublePrecision/) | `double[]` (4 entries) | `Span<double>` |
| [`SinglePole/SinglePrecision`](src/CartPolePhysics/SinglePole/SinglePrecision/) | `float[]` (4 entries) | `float[]` |
| [`DoublePole/DoublePrecision`](src/CartPolePhysics/DoublePole/DoublePrecision/) | `double[]` (6 entries) | `double[]` |
| [`DoublePole/SinglePrecision`](src/CartPolePhysics/DoublePole/SinglePrecision/) | `float[]` (6 entries) | `float[]` |

`CartSinglePoleEquations` and `CartDoublePoleEquations` calculate the cart's horizontal acceleration and each pole's angular acceleration from the [current state](memory/terminology.md#state) and the horizontal force on the cart.

`CartSinglePolePhysics` and `CartDoublePolePhysics` use forward Euler. The `RK2` subclasses use Heun's method and the `RK4` subclasses use classical fourth-order Runge-Kutta. All three [integration methods](memory/physics.md#one-update) advance the state array in place by `Tau` seconds per call to `Update(f)`. The force `f` (in newtons, positive to the right) stays constant throughout the step.

### CartPoleConsole

To generate the data for the [paper figures](memory/plots.md#reproduce-the-figures), run this command from the repository root with a fresh output directory.

```sh
dotnet run --project src/CartPoleConsole -c Release -- tmp/angles
```

The console creates the directory if needed. With no arguments it writes to the current directory. **It overwrites existing files with the same names.**

The console simulates one pole in double precision for 15 seconds with no applied force. It writes six CSV files, one for each combination of method (Euler or RK4) and timestep (0.001, 0.005 or 0.01 seconds). For example, `theta-RK1-tau0_005.csv` contains the Euler run with a 0.005-second step.

Each CSV starts with `time,theta`. The two columns give elapsed time in seconds and the unwrapped pole angle in radians, measured clockwise from upright. The first sample records the release at time zero. Each subsequent sample records the end of a step.

#### Reproduce Table 5

Run the following from the repository root with the .NET 10 SDK.

```sh
dotnet run --project src/CartPoleConsole -c Release -- --table5
```

The command uses the paper's Table 4 parameters and a 15-second run with zero applied force. It compares the unwrapped pole angle at each candidate step end with an RK4 reference calculated at 0.001-second intervals. Linear interpolation supplies the reference angle between those intervals. For each method the command prints the passing count and its adjacent coarser failure. A passing run has a maximum absolute pole-angle error strictly below 0.01 radians.

The `--analyse` command reports the older endpoint search using pole-angle error at 15 seconds and the single-versus-double precision comparison in section 6.4.

### CartPoleWinForms

The Windows Forms app simulates a cart with two poles for 15 seconds with no applied force. Three panels share a time axis and show both pole angles (rad), cart position (m) and cart velocity (m/s). Zooming along the time axis in one panel updates all three.

Run the app on Windows from the repository root.

```sh
dotnet run --project src/CartPoleWinForms -c Release
```

