using System;
using System.Linq;
using CartPolePhysics.DoublePole.DoublePrecision;
using CartPoleWinForms;
using Xunit;

namespace CartPolePhysics.Tests;

public class GraphSimulationTests
{
    [Fact]
    public void SamplesIncludeReleaseAndEveryStepEndThroughFifteenSeconds()
    {
        GraphSample[] samples = GraphSimulation.Run().ToArray();

        Assert.Equal(1501, samples.Length);
        Assert.Equal(new GraphSample(0, 0, 0, Math.PI / 2, Math.PI), samples[0]);
        Assert.Equal(0.01, samples[1].Time);
        // From horizontal rest, Heun advances the first angle by (3g / 4r) * Tau² / 2.
        Assert.Equal(Math.PI / 2 + 0.000735, samples[1].Theta1, 1e-12);
        Assert.Equal(15.0, samples[^1].Time);

        var physics = new CartDoublePolePhysicsRK2(0.01, [0, 0, Math.PI / 2, 0, Math.PI, 0]);
        for(int step=1; step <= 1500; step++)
        {
            physics.Update(0.0);
            GraphSample sample = samples[step];
            Assert.Equal(step / 100.0, sample.Time, 1e-12);
            Assert.Equal(physics.State[0], sample.X);
            Assert.Equal(physics.State[1], sample.Xv);
            Assert.Equal(physics.State[2], sample.Theta1);
            Assert.Equal(physics.State[4], sample.Theta2);
        }
    }
}
