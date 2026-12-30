using System;
using System.Numerics;

namespace CartPoleConsole;

internal static class SimulationSampling
{
    public static int GetStepCount<T>(T durationSecs, T tau) where T : IFloatingPointIeee754<T>
    {
        if(!T.IsFinite(tau) || tau <= T.Zero)
            throw new ArgumentOutOfRangeException(nameof(tau), tau, "The timestep must be finite and positive.");
        if(!T.IsFinite(durationSecs) || durationSecs < T.Zero)
            throw new ArgumentOutOfRangeException(nameof(durationSecs), durationSecs,
                "The duration must be finite and nonnegative.");

        T steps = T.Round(durationSecs / tau);
        // The exclusive upper bound is exact in both precisions. int.MaxValue rounds up in float.
        if(steps >= T.CreateChecked((long)int.MaxValue + 1))
            throw new ArgumentOutOfRangeException(nameof(durationSecs), durationSecs,
                "The rounded step count exceeds Int32.MaxValue.");
        if(!T.IsFinite(steps * tau))
            throw new ArgumentOutOfRangeException(nameof(durationSecs), durationSecs,
                "The final sample time must be finite.");

        return int.CreateChecked(steps);
    }
}
