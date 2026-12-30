using System;
using System.IO;
using System.Linq;
using System.Numerics;
using CartPoleConsole.DoublePole;
using CartPoleConsole.SinglePole;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class SimulationSamplingTests
{
    [Fact]
    public void MaximumStepCountCanStreamTheReleaseAndFirstUpdate()
    {
        CheckStart<double>(int.MaxValue);
        CheckStart(float.BitDecrement(2_147_483_648f));
    }

    static void CheckStart<T>(T durationSecs) where T : IFloatingPointIeee754<T>
    {
        var single = new CartSinglePoleSimulator<T>(durationSecs, new CartSinglePolePhysics<T>(T.One));
        var two = new CartDoublePoleSimulator<T>(durationSecs, new CartDoublePolePhysics<T>(T.One));
        T[] expected = [T.Zero, T.One];
        Assert.Equal(expected, single.Run().Take(2).Select(sample => sample.Time));
        Assert.Equal(expected, two.Run().Take(2).Select(sample => sample.Time));
    }

    [Theory]
    [InlineData(0.125, 0)]
    [InlineData(0.25, 1)]
    [InlineData(0.375, 2)]
    [InlineData(0.625, 2)]
    [InlineData(0.875, 4)]
    public void RecordingEndsAfterTheRoundedStepCountWithTiesToEven(double durationSecs, int steps)
    {
        const double tau = 0.25;
        var single = new CartSinglePoleSimulator<double>(durationSecs, new CartSinglePolePhysics<double>(tau));
        var two = new CartDoublePoleSimulator<double>(durationSecs, new CartDoublePolePhysics<double>(tau));
        var times = Enumerable.Range(0, steps + 1).Select(i => i * tau);

        Assert.Equal(times, single.Run().Select(sample => sample.Time));
        Assert.Equal(times, two.Run().Select(sample => sample.Time));
    }

    [Fact]
    public void RecordersRequireFinitePositiveTimestepsAndFiniteNonnegativeDurations()
    {
        CheckInputs<float>();
        CheckInputs<double>();
    }

    static void CheckInputs<T>() where T : IFloatingPointIeee754<T>
    {
        Reject(T.One, T.Zero, "tau");
        Reject(T.One, T.NegativeZero, "tau");
        foreach(T invalid in new[] { -T.One, T.NaN, T.NegativeInfinity, T.PositiveInfinity })
        {
            Reject(T.One, invalid, "tau");
            Reject(invalid, T.One, "durationSecs");
        }
    }

    [Fact]
    public void RecordersRejectUnrepresentableCountsAndEndTimesAtConstruction()
    {
        CheckLimits<float>();
        CheckLimits<double>();
        Reject(int.MaxValue + 0.5, 1.0, "durationSecs");
    }

    static void CheckLimits<T>() where T : IFloatingPointIeee754<T>
    {
        Reject(T.CreateChecked(2_147_483_648L), T.One, "durationSecs");
        Reject(T.One, T.Epsilon, "durationSecs");

        // The nearest whole number of steps is two, but the second timestamp overflows.
        T largest = T.BitDecrement(T.PositiveInfinity);
        Reject(largest, largest * T.CreateChecked(0.6), "durationSecs");
    }

    static void Reject<T>(T durationSecs, T tau, string parameter) where T : IFloatingPointIeee754<T>
    {
        // The physics library still accepts the step. Only the recorders require forward time.
        var single = new CartSinglePolePhysics<T>(tau);
        var two = new CartDoublePolePhysics<T>(tau);
        Assert.Throws<ArgumentOutOfRangeException>(parameter,
            () => new CartSinglePoleSimulator<T>(durationSecs, single));
        Assert.Throws<ArgumentOutOfRangeException>(parameter,
            () => new CartDoublePoleSimulator<T>(durationSecs, two));
    }

    [Fact]
    public void AnInvalidTimestepCannotWriteEvenTheCsvHeader()
    {
        using var writer = new StringWriter();
        var single = new CartSinglePolePhysics<double>(-0.01);
        var two = new CartDoublePolePhysics<double>(0.0);
        Assert.Throws<ArgumentOutOfRangeException>("tau",
            () => new CartSinglePoleSimulator<double>(1, single).WriteCsv(writer));
        Assert.Throws<ArgumentOutOfRangeException>("tau",
            () => new CartDoublePoleSimulator<double>(1, two).WriteCsv(writer));
        Assert.Empty(writer.ToString());
    }

    [Fact]
    public void RecordersRejectNullModelsAndWriters()
    {
        Assert.Throws<ArgumentNullException>("physics", () => new CartSinglePoleSimulator<float>(1, null!));
        Assert.Throws<ArgumentNullException>("physics", () => new CartDoublePoleSimulator<float>(1, null!));
        Assert.Throws<ArgumentNullException>("writer",
            () => new CartSinglePoleSimulator<float>(1, new CartSinglePolePhysics<float>()).WriteCsv(null!));
        Assert.Throws<ArgumentNullException>("writer",
            () => new CartDoublePoleSimulator<float>(1, new CartDoublePolePhysics<float>()).WriteCsv(null!));
    }

    [Fact]
    public void ZeroDurationWritesOnlyTheHeaderAndRelease()
    {
        CheckRelease<float>();
        CheckRelease<double>();
    }

    static void CheckRelease<T>() where T : IFloatingPointIeee754<T>
    {
        var single = new CartSinglePolePhysics<T>(T.One) { CartVelocity = T.One };
        var two = new CartDoublePolePhysics<T>(T.One) { CartVelocity = T.One };
        using var writer = new StringWriter();
        new CartSinglePoleSimulator<T>(T.Zero, single).WriteCsv(writer);
        new CartDoublePoleSimulator<T>(T.NegativeZero, two).WriteCsv(writer);

        using var reader = new StringReader(writer.ToString());
        Assert.Equal("time,theta", reader.ReadLine());
        Assert.Equal("0.000,0", reader.ReadLine());
        Assert.Equal("time,x,theta1,theta2", reader.ReadLine());
        Assert.Equal("0.000,0,0,0", reader.ReadLine());
        Assert.Null(reader.ReadLine());
        Assert.Equal(T.Zero, single.CartPosition);
        Assert.Equal(T.Zero, two.CartPosition);
    }
}
