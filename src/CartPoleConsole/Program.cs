using System;
using System.Globalization;
using System.IO;

namespace CartPoleConsole
{
    class Program
    {
        static void Main(string[] args)
        {
            Console.WriteLine("Cart and Pole Model Simulator");

            if(args.Length > 0 && args[0] == "--table5")
            {
                PaperAnalysis.RunTable5();
                return;
            }

            if(args.Length > 0 && args[0] == "--analyse")
            {
                PaperAnalysis.Run();
                return;
            }

            string outputDir = args.Length > 0 ? args[0] : Directory.GetCurrentDirectory();
            Directory.CreateDirectory(outputDir);

            GenerateSinglePoleData(outputDir, "RK1", 0.001, useRk4: false);
            GenerateSinglePoleData(outputDir, "RK1", 0.005, useRk4: false);
            GenerateSinglePoleData(outputDir, "RK1", 0.01, useRk4: false);
            GenerateSinglePoleData(outputDir, "RK4", 0.001, useRk4: true);
            GenerateSinglePoleData(outputDir, "RK4", 0.005, useRk4: true);
            GenerateSinglePoleData(outputDir, "RK4", 0.01, useRk4: true);
        }

        #region Private Methods [Single-Pole Double-Precision Floating-point Maths]

        private static void GenerateSinglePoleData(
            string outputDir,
            string methodName,
            double tau,
            bool useRk4)
        {
            double[] state = new double[4];
            state[2] = Math.PI / 2.0; // theta = 90 degrees.

            CartPolePhysics.SinglePole.DoublePrecision.CartSinglePolePhysics physics = useRk4
                ? new CartPolePhysics.SinglePole.DoublePrecision.CartSinglePolePhysicsRK4(tau, state)
                : new CartPolePhysics.SinglePole.DoublePrecision.CartSinglePolePhysics(tau, state);

            var sim = new SinglePole.DoublePrecision.CartSinglePoleSimulator(
                15.0,
                physics);

            sim.Run();

            string tauText = tau.ToString("0.###", CultureInfo.InvariantCulture).Replace('.', '_');
            string filename = Path.Combine(outputDir, $"theta-{methodName}-tau{tauText}.csv");
            Save(filename, sim.TimeSeries, sim.ThetaSeries);
            Console.WriteLine($"Saved {filename}");
        }

        private static void Save(
            string filename,
            double[] t_series,
            double[] theta_series)
        {
            using FileStream fs = File.Create(filename);
            using var sw = new StreamWriter(fs);

            sw.WriteLine("time,theta");

            for(int i=0; i < t_series.Length; i++)
            {
                sw.WriteLine(FormattableString.Invariant($"{t_series[i]:F3},{theta_series[i]:R}"));
            }
        }

        #endregion

        #region Private Methods [Single-Pole Single-Precision Floating-point Maths]

        private static SinglePole.SinglePrecision.CartSinglePoleSimulator InitSim_SinglePole_SinglePrecision()
        {
            // Initialise the simulation.
            float[] state = new float[4];
            state[2] = MathF.PI / 2f; // theta = 90 degrees.

            var sim = new SinglePole.SinglePrecision.CartSinglePoleSimulator(
                15f,
                new CartPolePhysics.SinglePole.SinglePrecision.CartSinglePolePhysicsRK4(1.0f / 6.0f, state));

            return sim;
        }

        private static void Save(
            string filename,
            float[] t_series,
            float[] theta_series)
        {
            using FileStream fs = File.Create(filename);
            using var sw = new StreamWriter(fs);

            sw.WriteLine("time,theta");

            for(int i = 0; i < t_series.Length; i++)
            {
                sw.WriteLine(FormattableString.Invariant($"{t_series[i]:F3},{theta_series[i]:R}"));
            }
        }

        #endregion

        #region Private Methods [Double-Pole Double-Precision Floating-point Maths]

        private static DoublePole.DoublePrecision.CartDoublePoleSimulator InitSim_DoublePole()
        {
            // Initialise the simulation.
            double[] state = new double[6];
            state[2] = Math.PI;
            state[4] = Math.PI;

            var sim = new DoublePole.DoublePrecision.CartDoublePoleSimulator(
                15.0,
                new CartPolePhysics.DoublePole.DoublePrecision.CartDoublePolePhysicsRK4(1f/16f, state));

            return sim;
        }

        private static void Save(
            string filename,
            double[] t_series,
            double[] x_series,
            double[] theta1_series,
            double[] theta2_series)
        {
            using FileStream fs = File.Create(filename);
            using var sw = new StreamWriter(fs);

            sw.WriteLine("time,x,theta1,theta2");

            for(int i = 0; i < t_series.Length; i++)
            {
                sw.WriteLine(FormattableString.Invariant($"{t_series[i]:F3},{x_series[i]:R},{theta1_series[i]:R},{theta2_series[i]:R}"));
            }
        }

        #endregion
    }
}
