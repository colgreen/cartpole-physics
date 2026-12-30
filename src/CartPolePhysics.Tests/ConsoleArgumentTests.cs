using System;
using System.Diagnostics;
using System.IO;
using System.Threading.Tasks;
using CartPoleConsole;
using Xunit;

namespace CartPolePhysics.Tests;

public class ConsoleArgumentTests : IDisposable
{
    private readonly DirectoryInfo _directory = Directory.CreateTempSubdirectory();

    [Fact]
    public async Task HelpDescribesTheCommandsWithoutWritingFiles()
    {
        var (exitCode, output, error) = await RunConsole("--help");

        Assert.Equal(0, exitCode);
        Assert.Empty(error);
        Assert.Contains("--table5", output);
        Assert.Contains("--analyse", output);
        Assert.Contains("output-directory", output);
        Assert.Contains("overwrite", output, StringComparison.OrdinalIgnoreCase);
        Assert.Empty(_directory.GetFileSystemInfos());
    }

    [Theory]
    [InlineData("--table-5")]
    [InlineData("-x")]
    [InlineData("")]
    [InlineData("  ")]
    [InlineData("--help", "extra")]
    [InlineData("--table5", "extra")]
    [InlineData("--analyse", "extra")]
    [InlineData("results", "--analyse")]
    [InlineData("results", "another")]
    public async Task InvalidArgumentsLeaveTheOutputDirectoryUntouched(params string[] args)
    {
        var results = _directory.CreateSubdirectory("results");
        string existing = Path.Combine(results.FullName, "theta-RK1-tau0_001.csv");
        File.WriteAllText(existing, "keep this file");

        var (exitCode, _, error) = await RunConsole(args);

        Assert.NotEqual(0, exitCode);
        Assert.Contains("Usage", error);
        Assert.Single(_directory.GetFileSystemInfos());
        Assert.Single(results.GetFileSystemInfos());
        Assert.Equal("keep this file", File.ReadAllText(existing));
    }

    [Theory]
    [InlineData()]
    [InlineData("my results")]
    [InlineData("./--example")]
    public async Task ValidExportsOverwriteTheNamedFiles(params string[] args)
    {
        var results = args.Length == 0 ? _directory : _directory.CreateSubdirectory(args[0]);
        string existing = Path.Combine(results.FullName, "theta-RK1-tau0_001.csv");
        File.WriteAllText(existing, "old data");

        var (exitCode, _, error) = await RunConsole(args);

        Assert.Equal(0, exitCode);
        Assert.Empty(error);
        Assert.Equal(6, results.GetFiles("*.csv").Length);
        using var reader = File.OpenText(existing);
        Assert.Equal("time,theta", reader.ReadLine());
    }

    // Give each invocation its own working directory without changing the test runner's.
    private async Task<(int ExitCode, string Output, string Error)> RunConsole(params string[] args)
    {
        var startInfo = new ProcessStartInfo(Environment.GetEnvironmentVariable("DOTNET_HOST_PATH") ?? "dotnet")
        {
            WorkingDirectory = _directory.FullName,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        startInfo.ArgumentList.Add(typeof(Program).Assembly.Location);
        foreach(string arg in args)
            startInfo.ArgumentList.Add(arg);

        using var process = Process.Start(startInfo)!;
        var output = process.StandardOutput.ReadToEndAsync();
        var error = process.StandardError.ReadToEndAsync();
        await process.WaitForExitAsync();
        return (process.ExitCode, await output, await error);
    }

    public void Dispose() => _directory.Delete(recursive: true);
}
