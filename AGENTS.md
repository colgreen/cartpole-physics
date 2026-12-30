At the start of each session, read and follow [Lode Working](lode-working.md).
Then read the [project summary](memory/summary.md) for context and any work in progress.
Project-specific rules in this file take precedence.

## Working on cartpole-physics

- Keep the [shared instructions](lode-working.md) and their [licence and attribution](lode-working.LICENSE) together and unchanged. Keep local guidance here.
- Use the [map](memory/map.md) to find the implementation, tests and paper passages for the subject. Treat the separate SharpNEAT website checkout as a read-only reference. Keep this project's findings here.
- For a physics change, check the affected pole counts and both precisions. Follow the [state and units](memory/terminology.md) through the equations, integrator and caller. Keep the maths easy to compare with the paper.
- When reporting a numerical result, identify the paper revision and section, equation or table, the code and inputs, the measured quantity, units, sample times and tolerance where applicable. Distinguish a local measurement from a published value. Record disagreements alongside the subject and follow the [discrepancy procedure](lode-working.md#discuss-discrepancies-before-acting).
- Use LF as specified in [.gitattributes](.gitattributes) and [.editorconfig](.editorconfig). Use ignored root `tmp/` for disposable checks. The CSVs and PNGs in [r-ggplot2](r-ggplot2/) are tracked evidence. Generate comparisons in a fresh directory using [the plotting instructions](memory/plots.md#reproduce-the-figures).

## Checks from the repository root

The projects target .NET 10. The full [solution](src/CartPolePhysics.slnx) includes a Windows Forms app and its [offscreen graph tests](memory/plots.md#winforms-graph). Run these checks on Windows. The physics and sampler tests can also run separately on other platforms.

```sh
dotnet build src/CartPolePhysics.slnx -c Release
dotnet test src/CartPolePhysics.Tests -c Release
dotnet test src/CartPoleWinForms.Tests -c Release
```

For changes affecting the single-pole equations, integration or paper results, compare the relevant [experiment outputs](memory/experiments.md) with the results of these commands.

```sh
dotnet run --project src/CartPoleConsole -c Release -- --table5
dotnet run --project src/CartPoleConsole -c Release -- --analyse
```

The commands print measurements. Check the values, including the adjacent failures for Table 5. A successful exit alone does not establish agreement. Report the relevant checks and any gaps.
