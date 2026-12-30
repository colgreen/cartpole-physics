using System;
using Xunit;
using static CartPoleConsole.PaperAnalysis;

namespace CartPolePhysics.Tests;

public class PaperAnalysisTests
{
    [Fact]
    public void Table5CountsPassAndAdjacentCoarserCountsFail()
    {
        // Section 6.2 of the 7 December 2026 paper. Compare unrounded peak errors in radians.
        var experiment = new Table5Experiment();
        Assert.Equal(0.001, experiment.ReferenceTau);
        CheckBoundary(IntegrationMethod.RK4, 168);
        CheckBoundary(IntegrationMethod.RK2, 1_053);
        CheckBoundary(IntegrationMethod.Euler, 1_203_384);

        void CheckBoundary(IntegrationMethod method, int steps)
        {
            double passing = experiment.MeasurePeakAngleError(method, steps);
            double failing = experiment.MeasurePeakAngleError(method, steps - 1);
            Assert.True(passing >= 0 && passing < 0.01,
                $"{method} at {steps} steps should pass, got {passing:R} rad.");
            Assert.True(double.IsFinite(failing) && failing >= 0.01,
                $"{method} at {steps - 1} steps should fail, got {failing:R} rad.");
        }
    }

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(16)]
    [InlineData(1_053)]
    [InlineData(1_203_384)]
    public void SearchFindsTheFirstCountStrictlyBelowTolerance(int firstPassing)
    {
        int result = FindPassingStepCount(
            steps => steps < firstPassing ? 0.01 : Math.BitDecrement(0.01));

        Assert.Equal(firstPassing, result);
    }
}
