# Redzen.CartPolePhysics

Simulate a cart with one or two independently hinged poles in .NET 10. Your code supplies the horizontal force at each step. The library has no package dependencies.

## Release a pole from rest

Start with the pole pointing horizontally to the right and advance the simulation by one millisecond.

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

`Update(f)` holds the force constant for `Tau` seconds and updates the state in place. Force is measured in newtons, positive to the right. Angles are unwrapped radians measured clockwise from upright. Use `physics.State.ToArray()` for a snapshot.

## Choose a model

| Poles | Namespace | Fourth-order Runge-Kutta |
| --- | --- | --- |
| One | `CartPolePhysics.SinglePole` | `CartSinglePolePhysicsRK4<T>` |
| Two | `CartPolePhysics.DoublePole` | `CartDoublePolePhysicsRK4<T>` |

Use `float` or `double` for `T`. Replace `RK4` with `RK2` for Heun’s method or omit the suffix for forward Euler. Check your timestep by comparing results with a smaller step.

See the [equations of motion](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html), [state layout and units](https://github.com/colgreen/cartpole-physics/blob/main/memory/terminology.md#state) and [source code and experiments](https://github.com/colgreen/cartpole-physics).
