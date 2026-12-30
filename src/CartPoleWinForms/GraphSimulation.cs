using System;
using System.Collections.Generic;
using CartPolePhysics.DoublePole;

namespace CartPoleWinForms;

internal readonly record struct GraphSample(double Time, double X, double Xv, double Theta1, double Theta2);

internal static class GraphSimulation
{
    public const int DurationSecs = 15;

    public static IEnumerable<GraphSample> Run()
    {
        var physics = new CartDoublePolePhysicsRK2<double>(0.01)
        {
            Pole1Angle = Math.PI / 2,
            Pole2Angle = Math.PI
        };
        int steps = (int)Math.Round(DurationSecs / physics.Tau);

        // Sample zero is the release. Sample i follows exactly i updates.
        for(int step=0; step <= steps; step++)
        {
            if(step > 0)
                physics.Update(0.0);

            yield return new GraphSample(
                step * physics.Tau, physics.CartPosition, physics.CartVelocity,
                physics.Pole1Angle, physics.Pole2Angle);
        }
    }
}
