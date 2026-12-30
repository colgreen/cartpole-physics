using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using CartPolePhysics.SinglePole;

namespace CartPoleConsole.SinglePole;

internal readonly record struct SinglePoleSample<T>(T Time, T CartPosition, T CartVelocity, T PoleAngle);

internal sealed class CartSinglePoleSimulator<T>(T durationSecs, CartSinglePolePhysics<T> physics)
    where T : IFloatingPointIeee754<T>
{
    private readonly int _steps = SimulationSampling.GetStepCount(
        durationSecs, (physics ?? throw new ArgumentNullException(nameof(physics))).Tau);

    /// <summary>
    /// Yields the current state at time zero, then one sample per zero-force step.
    /// Each enumeration advances the supplied model.
    /// </summary>
    public IEnumerable<SinglePoleSample<T>> Run()
    {
        yield return Sample(T.Zero);
        for(int i=0; i < _steps; i++)
        {
            physics.Update(T.Zero);
            yield return Sample(T.CreateChecked(i + 1) * physics.Tau);
        }
    }

    private SinglePoleSample<T> Sample(T time)
        => new(time, physics.CartPosition, physics.CartVelocity, physics.PoleAngle);

    /// <summary>
    /// Runs the simulation and writes time (s) and pole angle (rad).
    /// </summary>
    public void WriteCsv(TextWriter writer)
    {
        ArgumentNullException.ThrowIfNull(writer);
        writer.WriteLine("time,theta");
        foreach(var sample in Run())
        {
            writer.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{sample.Time:F3},{sample.PoleAngle:R}"));
        }
    }
}
