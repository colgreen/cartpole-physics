# cartpole-physics

This C# library simulates a cart with one or two independently hinged poles. It accompanies [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html).

[Reproduce Table 5](#reproduce-table-5) · [Plot Figures 5 and 6](#generate-data-for-figures-5-and-6) · [Find equations, code and tests](memory/map.md)

## CartPolePhysics

Install [Redzen.CartPolePhysics](https://www.nuget.org/packages/Redzen.CartPolePhysics/1.0.0) from your .NET 10 project directory.

```sh
dotnet add package Redzen.CartPolePhysics --version 1.0.0
```

This example releases a horizontal pole from rest and advances the simulation by 1 ms.

```csharp
using System;
using CartPolePhysics.SinglePole;

var physics = new CartSinglePolePhysicsRK4<double>(tau: 0.001)
{
    PoleAngle = Math.PI / 2
};

physics.Update(0); // No applied force.
Console.WriteLine(physics.PoleAngle);
```

`Update(f)` advances the state in place by `Tau` seconds. The horizontal force `f` (in newtons, positive to the right) stays constant throughout the step. Angles are unwrapped radians measured clockwise from upright.

| Namespace | Equations | RK4 integrator | State length |
| --- | --- | --- | --- |
| [`CartPolePhysics.SinglePole`](src/CartPolePhysics/SinglePole/) | `CartSinglePoleEquations<T>` | `CartSinglePolePhysicsRK4<T>` | 4 |
| [`CartPolePhysics.DoublePole`](src/CartPolePhysics/DoublePole/) | `CartDoublePoleEquations<T>` | `CartDoublePolePhysicsRK4<T>` | 6 |

Use `float` or `double` for `T`. For [Heun's method](memory/physics.md#one-update), replace `RK4` with `RK2`. Omit the suffix for forward Euler. For routine simulations, [use Heun or RK4](memory/summary.md#using-the-library) and check the result with a smaller timestep.

The [state properties](memory/terminology.md#state) and `physics.State` share storage. Use `physics.State.ToArray()` for a snapshot.

The [core library](src/CartPolePhysics/) uses the [MIT licence](src/CartPolePhysics/LICENSE.txt). To build from source, reference [CartPolePhysics.csproj](src/CartPolePhysics/CartPolePhysics.csproj) directly.

## CartPoleConsole

Run the commands below from the repository root with the .NET 10 SDK.

### Reproduce Table 5

```sh
dotnet run --project src/CartPoleConsole -c Release -- --table5
```

Table 5 (§6.2, 7 December 2026 revision) requires an absolute error below 0.01 rad in the unwrapped pole angle at **every step end** over 15 s. Compare each method's passing count and the failure with one fewer step against the [recorded results](memory/experiments.md#table-5).

Use `--analyse` for the [older final-angle search](memory/experiments.md#why-the-older-search-differs) and the [§6.4 precision comparison](memory/experiments.md#precision-comparison).

### Generate data for Figures 5 and 6

**Use a fresh directory and check the exit code before plotting.** The console overwrites matching files one at a time. Without an argument it writes to the current directory.

```sh
dotnet run --project src/CartPoleConsole -c Release -- tmp/angles
```

This writes six single-pole CSVs for Euler and RK4. Follow the [R instructions](memory/plots.md#reproduce-the-figures) or browse the [data, scripts and plots](r-ggplot2/).

Use `--help` for options and path syntax. For custom runs, see the [console recorder examples](memory/plots.md#recorder-examples).

## CartPoleWinForms

On Windows, run the [two-pole demo](memory/plots.md#winforms-graph) to plot both pole angles, cart position and cart velocity on a shared time axis.

```sh
dotnet run --project src/CartPoleWinForms -c Release
```
