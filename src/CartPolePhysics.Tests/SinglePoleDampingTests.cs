using System;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class SinglePoleDampingTests
{
    // The worked example in section 6.3 uses the Table 4 parameters.
    // Both the cart and the pole are moving, so both damping terms contribute.
    const double ExpectedCartAcceleration = 0.640609;
    const double ExpectedPoleAcceleration = 6.502825;

    [Fact]
    public void DoublePrecisionMatchesWorkedExample()
    {
        var equations = new CartSinglePoleEquations<double>();
        ReadOnlySpan<double> state = [0, 0.2, Math.PI / 6, 0.5];

        equations.CalcAccelerations(state, 1, out double cart, out double pole);

        // The paper rounds each acceleration to six decimal places.
        Assert.Equal(ExpectedCartAcceleration, cart, 5e-7);
        Assert.Equal(ExpectedPoleAcceleration, pole, 5e-7);
    }

    [Fact]
    public void SinglePrecisionMatchesWorkedExample()
    {
        var equations = new CartSinglePoleEquations<float>();
        ReadOnlySpan<float> state = [0, 0.2f, MathF.PI / 6, 0.5f];

        equations.CalcAccelerations(state, 1, out float cart, out float pole);

        // Allow for rounding the inputs and intermediate results to float.
        Assert.Equal(ExpectedCartAcceleration, cart, 1e-6);
        Assert.Equal(ExpectedPoleAcceleration, pole, 1e-6);
    }
}
