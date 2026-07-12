using System;
using DoublePrecision = CartPolePhysics.SinglePole.DoublePrecision;
using SinglePrecision = CartPolePhysics.SinglePole.SinglePrecision;

namespace CartPoleConsole;

internal static class PaperAnalysis
{
    private const double Duration = 15.0;
    private const double ErrorTolerance = 0.01;
    private const int ReferenceSteps = 3_000_000;

    public static void Run()
    {
        double referenceTheta = SimulateDouble(IntegrationMethod.RK4, ReferenceSteps);
        Console.WriteLine($"Reference: RK4, tau={Duration / ReferenceSteps:R}, theta(15)={referenceTheta:R}");

        Console.WriteLine("Table 5 threshold search (signed error = candidate - reference):");
        PrintThreshold(IntegrationMethod.RK4, referenceTheta);
        PrintThreshold(IntegrationMethod.RK2, referenceTheta);
        PrintThreshold(IntegrationMethod.Euler, referenceTheta);

        Console.WriteLine("Single versus double precision at tau=0.001:");
        const int precisionSteps = 15_000;
        PrintPrecisionComparison(IntegrationMethod.Euler, precisionSteps);
        PrintPrecisionComparison(IntegrationMethod.RK2, precisionSteps);
        PrintPrecisionComparison(IntegrationMethod.RK4, precisionSteps);
    }

    private static void PrintThreshold(IntegrationMethod method, double referenceTheta)
    {
        int acceptedSteps = FindMinimumAcceptedStepCount(method, referenceTheta);
        double theta = SimulateDouble(method, acceptedSteps);
        double error = theta - referenceTheta;

        int rejectedSteps = acceptedSteps - 1;
        double rejectedError = SimulateDouble(method, rejectedSteps) - referenceTheta;

        Console.WriteLine(
            $"  {method}: steps={acceptedSteps}, tau={Duration / acceptedSteps:R}, " +
            $"theta={theta:R}, error={error:R}; adjacent coarser steps={rejectedSteps}, " +
            $"error={rejectedError:R}");
    }

    private static int FindMinimumAcceptedStepCount(IntegrationMethod method, double referenceTheta)
    {
        int rejectedSteps = 1;
        int acceptedSteps = 2;

        while(!IsAccepted(method, acceptedSteps, referenceTheta))
        {
            rejectedSteps = acceptedSteps;
            acceptedSteps *= 2;
        }

        while(acceptedSteps - rejectedSteps > 1)
        {
            int steps = rejectedSteps + ((acceptedSteps - rejectedSteps) / 2);
            if(IsAccepted(method, steps, referenceTheta))
                acceptedSteps = steps;
            else
                rejectedSteps = steps;
        }

        return acceptedSteps;
    }

    private static bool IsAccepted(IntegrationMethod method, int steps, double referenceTheta)
    {
        double error = SimulateDouble(method, steps) - referenceTheta;
        return Math.Abs(error) < ErrorTolerance;
    }

    private static double SimulateDouble(IntegrationMethod method, int steps)
    {
        double[] state = new double[4];
        state[2] = Math.PI / 2.0;
        double tau = Duration / steps;

        DoublePrecision.CartSinglePolePhysics physics = method switch
        {
            IntegrationMethod.Euler => new DoublePrecision.CartSinglePolePhysics(tau, state),
            IntegrationMethod.RK2 => new DoublePrecision.CartSinglePolePhysicsRK2(tau, state),
            IntegrationMethod.RK4 => new DoublePrecision.CartSinglePolePhysicsRK4(tau, state),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };

        for(int i=0; i < steps; i++)
            physics.Update(0.0);

        return physics.State[2];
    }

    private static void PrintPrecisionComparison(IntegrationMethod method, int steps)
    {
        double[] doubleState = new double[4];
        doubleState[2] = Math.PI / 2.0;
        float[] singleState = new float[4];
        singleState[2] = MathF.PI / 2f;

        double tau = Duration / steps;
        float tauSingle = (float)tau;

        DoublePrecision.CartSinglePolePhysics doublePhysics = method switch
        {
            IntegrationMethod.Euler => new DoublePrecision.CartSinglePolePhysics(tau, doubleState),
            IntegrationMethod.RK2 => new DoublePrecision.CartSinglePolePhysicsRK2(tau, doubleState),
            IntegrationMethod.RK4 => new DoublePrecision.CartSinglePolePhysicsRK4(tau, doubleState),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };

        SinglePrecision.CartSinglePolePhysics singlePhysics = method switch
        {
            IntegrationMethod.Euler => new SinglePrecision.CartSinglePolePhysics(tauSingle, singleState),
            IntegrationMethod.RK2 => new SinglePrecision.CartSinglePolePhysicsRK2(tauSingle, singleState),
            IntegrationMethod.RK4 => new SinglePrecision.CartSinglePolePhysicsRK4(tauSingle, singleState),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };

        double maxDifference = Math.Abs(doublePhysics.State[2] - singlePhysics.State[2]);
        for(int i=0; i < steps; i++)
        {
            doublePhysics.Update(0.0);
            singlePhysics.Update(0f);
            maxDifference = Math.Max(
                maxDifference,
                Math.Abs(doublePhysics.State[2] - singlePhysics.State[2]));
        }

        double finalDifference = singlePhysics.State[2] - doublePhysics.State[2];
        Console.WriteLine(
            $"  {method}: max_abs_theta_difference={maxDifference:R}, " +
            $"signed_final_difference_single_minus_double={finalDifference:R}");
    }

    private enum IntegrationMethod
    {
        Euler,
        RK2,
        RK4
    }
}
