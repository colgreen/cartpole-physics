using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using CartPoleConsole;
using CartPoleConsole.DoublePole;
using CartPoleConsole.SinglePole;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class ConsoleSimulationTests : IDisposable
{
    private readonly CultureInfo _originalCulture = CultureInfo.CurrentCulture;

    public ConsoleSimulationTests()
    {
        var culture = (CultureInfo)CultureInfo.InvariantCulture.Clone();
        culture.NumberFormat.NumberDecimalSeparator = ",";
        CultureInfo.CurrentCulture = culture;
    }

    public void Dispose() => CultureInfo.CurrentCulture = _originalCulture;

    [Fact]
    public void FigureFilesUseTheNamedMethodAndInvariantFormatAtEveryStep()
    {
        var directory = Directory.CreateTempSubdirectory();
        try
        {
            Program.GenerateFigureData(directory.FullName);
            var files = directory.GetFiles().ToDictionary(file => file.Name);
            Assert.Equal(6, files.Count);
            CheckFile("theta-RK1-tau0_001.csv", 15_000, new CartSinglePolePhysics<double>(0.001));
            CheckFile("theta-RK1-tau0_005.csv", 3000, new CartSinglePolePhysics<double>(0.005));
            CheckFile("theta-RK1-tau0_01.csv", 1500, new CartSinglePolePhysics<double>(0.01));
            CheckFile("theta-RK4-tau0_001.csv", 15_000, new CartSinglePolePhysicsRK4<double>(0.001));
            CheckFile("theta-RK4-tau0_005.csv", 3000, new CartSinglePolePhysicsRK4<double>(0.005));
            CheckFile("theta-RK4-tau0_01.csv", 1500, new CartSinglePolePhysicsRK4<double>(0.01));

            void CheckFile(string name, int steps, CartSinglePolePhysics<double> expected)
            {
                using var reader = files[name].OpenText();
                CheckSinglePoleCsv(reader, steps, expected,
                    i => (15.0 * i / steps).ToString("F3", CultureInfo.InvariantCulture));
            }
        }
        finally
        {
            directory.Delete(recursive: true);
        }
    }

    [Fact]
    public void SinglePoleFloatExampleIncludesReleaseAndEveryRK4Step()
    {
        using var writer = new StringWriter();
        SimulationExamples.SinglePoleSinglePrecision().WriteCsv(writer);
        using var reader = new StringReader(writer.ToString());
        var expected = new CartSinglePolePhysicsRK4<float>(1f / 6f);
        CheckSinglePoleCsv(reader, 90, expected,
            i => (i * expected.Tau).ToString("R", CultureInfo.InvariantCulture));
    }

    private static void CheckSinglePoleCsv<T>(
        TextReader reader, int steps, CartSinglePolePhysics<T> expected, Func<int, string> timeAtStep)
        where T : IFloatingPointIeee754<T>
    {
        expected.PoleAngle = T.Pi / T.CreateChecked(2);
        Assert.Equal("time,theta", reader.ReadLine());
        for(int i=0; i <= steps; i++)
        {
            if(i > 0)
                expected.Update(T.Zero);

            Assert.Equal(FormattableString.Invariant($"{timeAtStep(i)},{expected.PoleAngle:R}"),
                reader.ReadLine());
        }
        Assert.Null(reader.ReadLine());
    }

    [Fact]
    public void DoublePoleFloatExampleWritesCartPositionAndBothAnglesInOrder()
    {
        var expected = new CartDoublePolePhysicsRK2<float>(0.01f)
        {
            Pole1Angle = MathF.PI / 2,
            Pole2Angle = MathF.PI
        };
        CheckDoublePoleExample(SimulationExamples.DoublePoleSinglePrecision, 1500, expected);
    }

    [Fact]
    public void DoublePoleDoubleExampleIncludesReleaseAndEveryRK4Step()
    {
        var expected = new CartDoublePolePhysicsRK4<double>(1.0 / 16)
        {
            Pole1Angle = Math.PI,
            Pole2Angle = Math.PI
        };
        CheckDoublePoleExample(SimulationExamples.DoublePoleDoublePrecision, 240, expected);
    }

    private static void CheckDoublePoleExample<T>(
        Func<CartDoublePoleSimulator<T>> create, int steps, CartDoublePolePhysics<T> expected)
        where T : IFloatingPointIeee754<T>
    {
        using var writer = new StringWriter();
        create().WriteCsv(writer);
        using var reader = new StringReader(writer.ToString());
        using var samples = create().Run().GetEnumerator();
        Assert.Equal("time,x,theta1,theta2", reader.ReadLine());
        for(int i=0; i <= steps; i++)
        {
            if(i > 0)
                expected.Update(T.Zero);

            Assert.True(samples.MoveNext());
            Assert.Equal(new DoublePoleSample<T>(
                T.CreateChecked(i) * expected.Tau, expected.CartPosition, expected.CartVelocity,
                expected.Pole1Angle, expected.Pole2Angle), samples.Current);
            Assert.Equal(FormattableString.Invariant(
                $"{samples.Current.Time:R},{expected.CartPosition:R},{expected.Pole1Angle:R},{expected.Pole2Angle:R}"),
                reader.ReadLine());
        }
        Assert.False(samples.MoveNext());
        Assert.Null(reader.ReadLine());
    }

    [Fact]
    public void SubMillisecondTimesRoundTripInBothRecorders()
    {
        CheckTimes<float>();
        CheckTimes<double>();
    }

    private static void CheckTimes<T>() where T : IFloatingPointIeee754<T>
    {
        T tau = T.CreateChecked(0.00025);
        T duration = T.CreateChecked(4) * tau;
        using var writer = new StringWriter();
        new CartSinglePoleSimulator<T>(duration, new CartSinglePolePhysics<T>(tau)).WriteCsv(writer);
        new CartDoublePoleSimulator<T>(duration, new CartDoublePolePhysics<T>(tau)).WriteCsv(writer);

        using var reader = new StringReader(writer.ToString());
        CheckRows("time,theta", 2);
        CheckRows("time,x,theta1,theta2", 4);
        Assert.Null(reader.ReadLine());

        void CheckRows(string header, int columns)
        {
            Assert.Equal(header, reader.ReadLine());
            for(int i=0; i <= 4; i++)
            {
                string[] fields = Assert.IsType<string>(reader.ReadLine()).Split(',');
                Assert.Equal(columns, fields.Length);
                Assert.Equal(T.CreateChecked(i) * tau, T.Parse(fields[0], CultureInfo.InvariantCulture));
            }
        }
    }

    [Fact]
    public void ReadingSamplesAdvancesOnlyAsFarAsRequested()
    {
        var physics = new CartSinglePolePhysics<double>(0.1) { CartVelocity = 1 };
        var simulator = new CartSinglePoleSimulator<double>(15, physics);
        using var samples = simulator.Run().GetEnumerator();
        Assert.True(samples.MoveNext());
        Assert.Equal(new SinglePoleSample<double>(0, 0, 1, 0), samples.Current);
        Assert.Equal(0, physics.CartPosition);
        Assert.True(samples.MoveNext());
        Assert.Equal(0.1, physics.CartPosition);
        Assert.Equal(new SinglePoleSample<double>(0.1, 0.1, physics.CartVelocity, 0), samples.Current);
    }
}
