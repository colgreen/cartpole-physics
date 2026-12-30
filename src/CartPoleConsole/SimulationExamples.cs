using System;
using CartPoleConsole.DoublePole;
using CartPoleConsole.SinglePole;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;

namespace CartPoleConsole;

// These examples are independent of the six CSVs for the paper.
internal static class SimulationExamples
{
    public static CartSinglePoleSimulator<float> SinglePoleSinglePrecision()
    {
        var physics = new CartSinglePolePhysicsRK4<float>(1f / 6f)
        {
            PoleAngle = MathF.PI / 2
        };
        return new CartSinglePoleSimulator<float>(15f, physics);
    }

    public static CartDoublePoleSimulator<double> DoublePoleDoublePrecision()
    {
        var physics = new CartDoublePolePhysicsRK4<double>(1.0 / 16)
        {
            Pole1Angle = Math.PI,
            Pole2Angle = Math.PI
        };
        return new CartDoublePoleSimulator<double>(15.0, physics);
    }

    public static CartDoublePoleSimulator<float> DoublePoleSinglePrecision()
    {
        // Use the WinForms release and Heun step in single precision.
        var physics = new CartDoublePolePhysicsRK2<float>(0.01f)
        {
            Pole1Angle = MathF.PI / 2,
            Pole2Angle = MathF.PI
        };
        return new CartDoublePoleSimulator<float>(15f, physics);
    }
}
