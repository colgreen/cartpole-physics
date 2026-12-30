using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using CartPolePhysics.DoublePole;

namespace CartPoleConsole.DoublePole;

internal readonly record struct DoublePoleSample<T>(
    T Time, T CartPosition, T CartVelocity, T Pole1Angle, T Pole2Angle);

internal sealed class CartDoublePoleSimulator<T>(T durationSecs, CartDoublePolePhysics<T> physics)
    where T : IFloatingPointIeee754<T>
{
    private readonly int _steps = SimulationSampling.GetStepCount(
        durationSecs, (physics ?? throw new ArgumentNullException(nameof(physics))).Tau);

    /// <summary>
    /// Yields the current state at time zero, then one sample per zero-force step.
    /// Each enumeration advances the supplied model.
    /// </summary>
    public IEnumerable<DoublePoleSample<T>> Run()
    {
        for(int step=0; step <= _steps; step++)
        {
            if(step > 0)
                physics.Update(T.Zero);

            yield return new DoublePoleSample<T>(
                T.CreateChecked(step) * physics.Tau,
                physics.CartPosition, physics.CartVelocity, physics.Pole1Angle, physics.Pole2Angle);
        }
    }

    /// <summary>
    /// Runs the simulation and writes time (s), cart position (m) and both pole angles (rad).
    /// </summary>
    public void WriteCsv(TextWriter writer)
    {
        ArgumentNullException.ThrowIfNull(writer);
        writer.WriteLine("time,x,theta1,theta2");
        foreach(var sample in Run())
        {
            writer.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{sample.Time:F3},{sample.CartPosition:R},{sample.Pole1Angle:R},{sample.Pole2Angle:R}"));
        }
    }
}
