# cartpole-physics

This C# library simulates a cart with one or two independently hinged poles. It accompanies [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html).

## Repository Overview

- [src/](src/) contains the .NET 10 library, console app, Windows Forms app and tests.
- [r-ggplot2/](r-ggplot2/) contains the CSV data, R scripts and plots for the paper.
- The [project summary](memory/summary.md) maps the equations to the code and tests. It also explains how to check the paper's results.

## Source Code Overview

### CartPolePhysics

Choose the number of poles with the namespace and the precision with the type argument. For example, this advances one pole in double precision from horizontal rest.

```csharp
using System;
using CartPolePhysics.SinglePole;

var physics = new CartSinglePolePhysicsRK4<double>(0.001)
{
    PoleAngle = Math.PI / 2
};
physics.Update(0); // Advance by 1 ms with zero applied force.
double angle = physics.PoleAngle;
```

| Namespace | Equations | Forward Euler | State length |
| --- | --- | --- | --- |
| [`CartPolePhysics.SinglePole`](src/CartPolePhysics/SinglePole/) | `CartSinglePoleEquations<T>` | `CartSinglePolePhysics<T>` | 4 |
| [`CartPolePhysics.DoublePole`](src/CartPolePhysics/DoublePole/) | `CartDoublePoleEquations<T>` | `CartDoublePolePhysics<T>` | 6 |

The `RK2` subclasses use Heun's method and the `RK4` subclasses use classical fourth-order Runge-Kutta. All three [integration methods](memory/physics.md#one-update) advance the [state](memory/terminology.md#state) in place by `Tau` seconds per call to `Update(f)`. The force `f` (in newtons, positive to the right) stays constant throughout the step.

Both models expose writable `CartPosition` and `CartVelocity` properties. One pole has `PoleAngle` and `PoleAngularVelocity`. With two poles, use `Pole1Angle`, `Pole1AngularVelocity`, `Pole2Angle` and `Pole2AngularVelocity`. Angles are unwrapped radians measured clockwise from upright. See the [state layout and units](memory/terminology.md#state).

The properties and the writable `Span<T>` returned by `physics.State` share the same storage. Constructors accept `Memory<T>`. Arrays convert implicitly. For a state inside a larger buffer, pass `buffer.AsMemory(offset, 4)` or `buffer.AsMemory(offset, 6)`. Keep that storage valid for the life of the simulation. For [repeated reads in a tight loop](memory/terminology.md#cost-of-named-access), take the span once before the loop. Use `physics.State.ToArray()` for a snapshot.

To calculate just the accelerations, pass `physics.State`, an array or an exact slice such as `buffer.AsSpan(offset, 4)` to `CalcAccelerations`. It reads a `ReadOnlySpan<T>`. Both constructors and `CalcAccelerations` throw `ArgumentException` if the supplied view is shorter or longer than the model requires.

When supplying custom parameters, use finite, positive cart and pole masses (kg) and distances from each pivot to the pole's centre of mass (m). Both equations classes now throw `ArgumentOutOfRangeException` for invalid masses or distances. They check these values once at construction. You can reuse the same equations instance across simulations. Zero damping is valid.

**Migrating existing code.** Rebuild callers for the new constructor and `State` signatures. Assign collection expressions to a typed array first, for example `double[] state = [0, 0, Math.PI / 2, 0];`. Indexing `physics.State[i]` still works. Derived classes should use `State` in place of the former protected `_state` array.

For code using the old precision-specific namespaces, remove the `.DoublePrecision` or `.SinglePrecision` suffix and add `<double>` or `<float>` respectively to the class name. The library uses `where T : IFloatingPointIeee754<T>` and tests both precisions.

### CartPoleConsole

To generate the data for the [paper figures](memory/plots.md#reproduce-the-figures), run this command from the repository root with a fresh output directory.

```sh
dotnet run --project src/CartPoleConsole -c Release -- tmp/angles
```

The console creates the directory if needed. With no arguments it writes to the current directory. **It overwrites existing files with the same names.**

Use `--help`, `--table5` or `--analyse` on its own. The console rejects extra arguments, unknown switches and blank paths before writing files. Prefix a directory name that starts with a dash with `./`, as in `./--example`.

The console simulates one pole in double precision for 15 seconds with no applied force. It writes six CSV files, one for each combination of method (Euler or RK4) and timestep (0.001, 0.005 or 0.01 seconds). For example, `theta-RK1-tau0_005.csv` contains the Euler run with a 0.005-second step.

Each CSV starts with `time,theta`. The two columns give elapsed time in seconds and the unwrapped pole angle in radians, measured clockwise from upright. The first sample records the release at time zero. Each subsequent sample records the end of a step.

[SimulationExamples.cs](src/CartPoleConsole/SimulationExamples.cs) shows one pole with `float` and two poles with either precision. Within `CartPoleConsole`, you can read each sample as the simulation runs.

```csharp
foreach(var sample in SimulationExamples.DoublePoleSinglePrecision().Run())
    Console.WriteLine($"{sample.Time} s, {sample.CartVelocity} m/s");
```

To [stream CSV](memory/plots.md#console-sampling-options) from a fresh run, call `SimulationExamples.DoublePoleSinglePrecision().WriteCsv(writer)` with a `TextWriter`. Each run advances the model from its current state. By default, timestamps retain enough digits to read back the original sample time in the same precision. The six paper CSVs keep three decimal places for time.

The console recorders require a finite, positive timestep and a finite, nonnegative duration. A zero duration records just the release. The [sampling limits](memory/plots.md#console-sampling-options) apply only to the recorders.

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

