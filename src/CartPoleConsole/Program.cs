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

    private const string Usage = """
        Usage: CartPoleConsole [output-directory]
               CartPoleConsole --table5
               CartPoleConsole --analyse
               CartPoleConsole --help

        With no arguments, write the six figure CSVs in the current directory.
        Exports overwrite files with the same names. Use ./--example for a directory starting with a dash.
        --table5   Reproduce the paper's Table 5 timestep search.
        --analyse  Run the endpoint search and compare single and double precision.
        --help     Show this help.
        """;

    static int Main(string[] args)
    {
        if(args.Length > 1)
            return UsageError("Expected at most one argument.");

        string arg = args.Length == 0 ? Directory.GetCurrentDirectory() : args[0];
        const string title = "Cart and Pole Model Simulator";
        switch(arg)
        {
            case "--help":
                Console.WriteLine(Usage);
                break;
            case "--table5":
                Console.WriteLine(title);
                PaperAnalysis.RunTable5();
                break;
            case "--analyse":
                Console.WriteLine(title);
                PaperAnalysis.Run();
                break;
            default:
                if(string.IsNullOrWhiteSpace(arg))
                    return UsageError("The output directory cannot be blank.");
                if(arg.StartsWith('-'))
                    return UsageError($"Unknown option '{arg}'.");

                Console.WriteLine(title);
                GenerateFigureData(arg);
                break;
        }
        return 0;
    }

    private static int UsageError(string message)
    {
        Console.Error.WriteLine(message);
        Console.Error.WriteLine(Usage);
        return 1;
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
            simulator.WriteCsv(writer, useFigureTimeFormat: true);

        Console.WriteLine($"Saved {filename}");
    }
}
