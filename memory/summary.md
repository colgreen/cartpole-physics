# Cart-pole physics

This .NET 10 library simulates a cart with one or two independently hinged poles in `float` or `double`. It accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html) (revised 7 December 2026). The [map](map.md) links [paper sections](map.md#paper-and-review-records) to code, tests and data.

## Current position

**[Redzen.CartPolePhysics 1.0.0](plans/nuget-package.md) is awaiting review.** The [local package checks](verification.md#nuget-package) passed. Colin wants to review the verified package before publication. Nothing has been published to NuGet.org. Colin will revisit [SharpNEAT](physics.md#sharpneat-benchmark-compatibility) separately.

All agreed work from [both C# reviews](code-review.md#review-status) is complete. On 30 December 2026 the [Windows builds and all 117 tests](verification.md#windows-builds-and-tests) passed in Debug and Release at `98794c2`.

**Export to a fresh directory and check the exit code before plotting.** The console overwrites matching files one at a time. A failure can mix data from different runs. Colin [deferred changes to the exporter](plots.md#partial-csv-exports).

## Using the library

- **[Breaking API changes](terminology.md#pole-count-and-precision).** Integrators retain `Memory<T>` and expose a live, writable `Span<T>`. Supply [exactly four elements for one pole or six for two](terminology.md#state). Use finite, positive [masses and pivot-to-centre distances](terminology.md#inputs-and-parameters).
- **Check the timestep.** [Each update](physics.md#one-update) holds the caller’s horizontal force constant. In the damped, unforced [Table 4 experiment](experiments.md#energy-in-figure-5), Euler at the default 0.01 s step added energy over 15 s. For routine simulation §6.3 recommends Heun or RK4 and a comparison at a smaller step.

## Checking the results

Run the [repository checks](../AGENTS.md#checks-from-the-repository-root) from the root.

- For [`--table5`](experiments.md#table-5) (§6.2), check the passing counts and adjacent failures. The limit applies to unwrapped angle error at every candidate step end.
- [`--analyse`](experiments.md#why-the-older-search-differs) runs the older final-angle search and the [§6.4 precision comparison](experiments.md#precision-comparison).
- Use the [console and R workflow](plots.md#reproduce-the-figures) for Figures 5–6. The [WinForms graph](plots.md#winforms-graph) is a separate two-pole demonstration.
