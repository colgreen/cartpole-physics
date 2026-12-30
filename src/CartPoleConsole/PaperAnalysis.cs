using System;
using System.Globalization;
using CartPolePhysics.SinglePole;

namespace CartPoleConsole;

internal static class PaperAnalysis
{
    private const double Duration = 15.0;
    private const double ErrorTolerance = 0.01;
    private const int EndpointReferenceSteps = 3_000_000;
    private const int Table5ReferenceSteps = 15_000;

    public static void Run()
    {
        double referenceTheta = SimulateDouble(IntegrationMethod.RK4, EndpointReferenceSteps);
        Console.WriteLine(FormatReference(referenceTheta));

        Console.WriteLine("Endpoint-only search (signed pole-angle error at 15 seconds):");
        PrintThreshold(IntegrationMethod.RK4, referenceTheta);
        PrintThreshold(IntegrationMethod.RK2, referenceTheta);
        PrintThreshold(IntegrationMethod.Euler, referenceTheta);

        Console.WriteLine("Single versus double precision at tau=0.001:");
        foreach(var method in new[] { IntegrationMethod.Euler, IntegrationMethod.RK2, IntegrationMethod.RK4 })
        {
            var (maxDifference, finalDifference) = MeasurePrecisionDifference(method);
            Console.WriteLine(FormatPrecisionComparison(method, maxDifference, finalDifference));
        }
    }

    public static void RunTable5()
    {
        var experiment = new Table5Experiment();
        Console.WriteLine("Table 5 timestep search (maximum absolute pole-angle error at candidate step ends)");
        Console.WriteLine(FormattableString.Invariant($"Reference: RK4, tau={experiment.ReferenceTau:R} s, duration={Duration:R} s, tolerance < {ErrorTolerance:R} rad"));
        foreach(var method in new[] { IntegrationMethod.RK4, IntegrationMethod.RK2, IntegrationMethod.Euler })
        {
            double MeasureError(int steps) => experiment.MeasurePeakAngleError(method, steps);
            int passing = FindPassingStepCount(MeasureError);
            int failing = passing - 1;

            Console.WriteLine(method == IntegrationMethod.RK2 ? "RK2 (Heun)" : method.ToString());
            Console.WriteLine(FormattableString.Invariant(
                $"  Pass: steps={passing}, tau={Duration / passing:R} s, max_abs_error={MeasureError(passing):R} rad"));
            Console.WriteLine(FormattableString.Invariant(
                $"  Adjacent coarser failure: steps={failing}, tau={Duration / failing:R} s, max_abs_error={MeasureError(failing):R} rad"));
        }
    }

    internal sealed class Table5Experiment
    {
        private readonly CartSinglePoleEquations<double> _equations = new(
            g: 9.8, m: 0.1, m_c: 1.0, r: 0.5, b_p: 0.001, b_c: 0.1);
        private readonly double[] _referenceAngles = new double[Table5ReferenceSteps + 1];

        public Table5Experiment()
        {
            var reference = CreateDoubleSimulation(IntegrationMethod.RK4, Table5ReferenceSteps, _equations);
            ReferenceTau = reference.Tau;
            ReadOnlySpan<double> referenceState = reference.State;
            _referenceAngles[0] = referenceState[2];
            for(int i=1; i < _referenceAngles.Length; i++)
            {
                reference.Update(0.0);
                _referenceAngles[i] = referenceState[2];
            }
        }

        public double ReferenceTau { get; }

        public double MeasurePeakAngleError(IntegrationMethod method, int steps)
        {
            var candidate = CreateDoubleSimulation(method, steps, _equations);
            // Keep a live view so the angle read doesn't acquire a span on every step.
            ReadOnlySpan<double> candidateState = candidate.State;
            double maxError = 0.0;

            for(int i=0; i < steps; i++)
            {
                candidate.Update(0.0);

                // Locate candidate step end i + 1 on the reference grid.
                long position = (long)(i + 1) * Table5ReferenceSteps;
                int index = (int)(position / steps);
                long remainder = position % steps;
                double referenceAngle = _referenceAngles[index];
                if(remainder != 0)
                    referenceAngle += ((double)remainder / steps) * (_referenceAngles[index + 1] - referenceAngle);

                maxError = Math.Max(maxError, Math.Abs(candidateState[2] - referenceAngle));
            }
            return maxError;
        }
    }

    private static void PrintThreshold(IntegrationMethod method, double referenceTheta)
    {
        int acceptedSteps = FindPassingStepCount(
            steps => Math.Abs(SimulateDouble(method, steps) - referenceTheta));
        double theta = SimulateDouble(method, acceptedSteps);
        double error = theta - referenceTheta;

        int rejectedSteps = acceptedSteps - 1;
        double rejectedError = SimulateDouble(method, rejectedSteps) - referenceTheta;

        Console.WriteLine(FormatThreshold(method, acceptedSteps, theta, error, rejectedSteps, rejectedError));
    }

    internal static string FormatReference(double referenceTheta)
    {
        return string.Create(CultureInfo.InvariantCulture,
            $"Reference: RK4, tau={Duration / EndpointReferenceSteps:R}, theta(15)={referenceTheta:R}");
    }

    internal static string FormatThreshold(
        IntegrationMethod method, int acceptedSteps, double theta, double error, int rejectedSteps, double rejectedError)
    {
        return string.Create(CultureInfo.InvariantCulture,
            $"  {method}: steps={acceptedSteps}, tau={Duration / acceptedSteps:R}, " +
            $"theta={theta:R}, error={error:R}; adjacent coarser steps={rejectedSteps}, " +
            $"error={rejectedError:R}");
    }

    internal static int FindPassingStepCount(Func<int, double> measureAbsoluteError)
    {
        bool Passes(int steps) => measureAbsoluteError(steps) < ErrorTolerance;

        int rejectedSteps = 1;
        int acceptedSteps = 2;

        while(!Passes(acceptedSteps))
        {
            rejectedSteps = acceptedSteps;
            acceptedSteps = checked(acceptedSteps * 2);
        }

        while(acceptedSteps - rejectedSteps > 1)
        {
            int steps = rejectedSteps + ((acceptedSteps - rejectedSteps) / 2);
            if(Passes(steps))
                acceptedSteps = steps;
            else
                rejectedSteps = steps;
        }

        return acceptedSteps;
    }

    private static double SimulateDouble(IntegrationMethod method, int steps)
    {
        var physics = CreateDoubleSimulation(method, steps, new CartSinglePoleEquations<double>());
        for(int i=0; i < steps; i++)
            physics.Update(0.0);

        return physics.PoleAngle;
    }

    private static CartSinglePolePhysics<double> CreateDoubleSimulation(
        IntegrationMethod method, int steps, CartSinglePoleEquations<double> equations)
    {
        double[] state = new double[4];
        double tau = Duration / steps;

        CartSinglePolePhysics<double> physics = method switch
        {
            IntegrationMethod.Euler => new CartSinglePolePhysics<double>(tau, state, equations),
            IntegrationMethod.RK2 => new CartSinglePolePhysicsRK2<double>(tau, state, equations),
            IntegrationMethod.RK4 => new CartSinglePolePhysicsRK4<double>(tau, state, equations),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };
        physics.PoleAngle = Math.PI / 2.0;
        return physics;
    }

    internal static (double MaxAbsoluteDifference, double FinalSingleMinusDouble) MeasurePrecisionDifference(
        IntegrationMethod method)
    {
        const int steps = 15_000;
        double tau = Duration / steps;
        float tauSingle = (float)tau;

        var doublePhysics = CreateDoubleSimulation(method, steps, new CartSinglePoleEquations<double>());

        CartSinglePolePhysics<float> singlePhysics = method switch
        {
            IntegrationMethod.Euler => new CartSinglePolePhysics<float>(tauSingle),
            IntegrationMethod.RK2 => new CartSinglePolePhysicsRK2<float>(tauSingle),
            IntegrationMethod.RK4 => new CartSinglePolePhysicsRK4<float>(tauSingle),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };
        singlePhysics.PoleAngle = MathF.PI / 2f;

        ReadOnlySpan<double> doubleState = doublePhysics.State;
        ReadOnlySpan<float> singleState = singlePhysics.State;
        double maxDifference = Math.Abs(doubleState[2] - singleState[2]);
        for(int i=0; i < steps; i++)
        {
            doublePhysics.Update(0.0);
            singlePhysics.Update(0f);
            maxDifference = Math.Max(maxDifference, Math.Abs(doubleState[2] - singleState[2]));
        }

        return (maxDifference, singleState[2] - doubleState[2]);
    }

    internal static string FormatPrecisionComparison(IntegrationMethod method, double maxDifference, double finalDifference)
    {
        return string.Create(CultureInfo.InvariantCulture,
            $"  {method}: max_abs_theta_difference={maxDifference:R}, " +
            $"signed_final_difference_single_minus_double={finalDifference:R}");
    }

    internal enum IntegrationMethod
    {
        Euler,
        RK2,
        RK4
    }
}
