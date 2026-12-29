using System;
using System.Collections.Generic;
using CartPolePhysics.DoublePole.DoublePrecision;

namespace CartPoleWinForms;

internal readonly record struct GraphSample(double Time, double X, double Xv, double Theta1, double Theta2);

internal static class GraphSimulation
{
    public const int DurationSecs = 15;

    public static IEnumerable<GraphSample> Run()
    {
        var physics = new CartDoublePolePhysicsRK2(0.01, [0, 0, Math.PI / 2, 0, Math.PI, 0]);
        int steps = (int)Math.Round(DurationSecs / physics.Tau);

        // Sample zero is the release. Sample i follows exactly i updates.
        for(int step=0; step <= steps; step++)
        {
            if(step > 0)
                physics.Update(0.0);

            double[] state = physics.State;
            yield return new GraphSample(step * physics.Tau, state[0], state[1], state[2], state[4]);
        }
    }
}
