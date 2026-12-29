# cartpole-physics

C# source code for simulation of the cart and pole balancing task.

For details of this task, including derivations of the equations of motion, see the following technical research paper:

[Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html)

The source code in this repository can be considered to be supplementary material for that paper.

The [project summary](memory/summary.md) maps the equations to the code, tests and experiments, and explains how to check the paper's results.


## Repository Overview

This repository contains C# source code (src folder) for the cart-pole balancing task, and some R/ggplot2 scripts (r-ggplot2 folder) for creating plots for the above linked research paper.

## Source Code Overview

The source is written in C# and targets .NET 10.0. However, the physics/maths code should be easy to port to
any other language.

### CartPolePhysics
This project contains the maths/physics source code.

  * `Double`
    * `CartSinglePoleEquations.cs`
      * Contains the equations of motion for the cart-pole model, giving the horizontal acceleration of the cart and the angular acceleration of the pole for a given model state and external force f (a horizontal force pushing the cart left or right).
    * `CartSinglePolePhysics.cs`
      * Contains an instance of `CartSinglePoleEquations`, and applies Euler's method to update the model state from one timestep to the next. This is also the base class for `CartSinglePolePhysicsRK2` and `CartSinglePolePhysicsRK4`.
    * `CartSinglePolePhysicsRK2.cs`
      * Contains an instance of `CartSinglePoleEquations`, and applies the standard second-order Runge-Kutta method to update the model state from one timestep to the next.
    * `CartSinglePolePhysicsRK4.cs`
      * Contains an instance of `CartSinglePoleEquations`, and applies the classic fourth-order Runge-Kutta method to update the model state from one timestep to the next.

  * `Single`
    * The classes in this folder/namespace mirror exactly those of the 'Double' folder, but provide physics calculation based on single precision floating point maths.


### CartPoleConsole
A small console app that can be used to run a simulation and save a CSV file containing the model state at each timestep. The CSV file can then be used to make plots, e.g. with R and ggplot2.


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

