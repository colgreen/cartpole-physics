using System;
using System.Globalization;
using System.IO;
using CartPoleConsole.SinglePole;
using CartPolePhysics.SinglePole;

namespace CartPoleConsole;

internal static class Program
{
    // The enum names also appear in the filenames read by the R scripts.
    private enum CsvMethod { RK1, RK4 }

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

        GenerateFigureData(args.Length > 0 ? args[0] : Directory.GetCurrentDirectory());
    }

    internal static void GenerateFigureData(string outputDir)
    {
        ReadOnlySpan<double> timesteps = [0.001, 0.005, 0.01];
        Directory.CreateDirectory(outputDir);
        foreach(var method in Enum.GetValues<CsvMethod>())
        {
            foreach(double tau in timesteps)
                WriteSinglePoleCsv(outputDir, method, tau);
        }
    }

    private static void WriteSinglePoleCsv(string outputDir, CsvMethod method, double tau)
    {
        CartSinglePolePhysics<double> physics = method switch
        {
            CsvMethod.RK1 => new CartSinglePolePhysics<double>(tau),
            CsvMethod.RK4 => new CartSinglePolePhysicsRK4<double>(tau),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };
        physics.PoleAngle = Math.PI / 2;

        string tauText = tau.ToString("0.###", CultureInfo.InvariantCulture).Replace('.', '_');
        string filename = Path.Combine(outputDir, $"theta-{method}-tau{tauText}.csv");
        var simulator = new CartSinglePoleSimulator<double>(15.0, physics);
        using(var writer = new StreamWriter(filename))
            simulator.WriteCsv(writer);

        Console.WriteLine($"Saved {filename}");
    }
}
