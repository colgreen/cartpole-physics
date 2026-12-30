using CartPolePhysics.DoublePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class DoublePoleTimestepTests
{
    [Fact]
    public void EulerDefaultsToTenMilliseconds()
    {
        CheckDefaultStep(
            new CartDoublePolePhysics<double>(),
            new CartDoublePolePhysics<double>(new double[6]),
            new CartDoublePolePhysics<double>(0.01));
    }

    [Fact]
    public void HeunDefaultsToTenMilliseconds()
    {
        CheckDefaultStep(
            new CartDoublePolePhysicsRK2<double>(),
            new CartDoublePolePhysicsRK2<double>(new double[6]),
            new CartDoublePolePhysicsRK2<double>(0.01));
    }

    [Fact]
    public void RK4DefaultsToTenMilliseconds()
    {
        CheckDefaultStep(
            new CartDoublePolePhysicsRK4<double>(),
            new CartDoublePolePhysicsRK4<double>(new double[6]),
            new CartDoublePolePhysicsRK4<double>(0.01));
    }

    static void CheckDefaultStep(
        CartDoublePolePhysics<double> defaults,
        CartDoublePolePhysics<double> withState,
        CartDoublePolePhysics<double> explicitStep)
    {
        // Check the exact double value so a widened 0.01f cannot pass.
        Assert.Equal(0.01, defaults.Tau);
        Assert.Equal(0.01, withState.Tau);

        // Apply 1 N from upright rest to exercise the timestep in the integrator.
        defaults.Update(1.0);
        withState.Update(1.0);
        explicitStep.Update(1.0);

        Assert.Equal(explicitStep.State, defaults.State);
        Assert.Equal(explicitStep.State, withState.State);
    }
}
