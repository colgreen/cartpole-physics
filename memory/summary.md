# Cart-pole physics

This .NET 10 library simulates a cart with one or two independently hinged poles under a horizontal force supplied by the caller. It supports `float` and `double` and accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). The [map](map.md) connects the [7 December 2026 paper](map.md#paper-and-review-records) to the code, tests and data.

## Current position

All agreed work from [both C# reviews](code-review.md#review-status) is complete. The latest changes fixed [rectangle zoom](plots.md#rectangle-zoom) and added tests for [default hinge damping](code-review.md#two-pole-damping-tests) and the [precision report](experiments.md#precision-report-tests). No plan is active.

**Export to a fresh directory and check the exit code before plotting.** The console overwrites matching files one at a time. A failure can leave data from different runs together. Colin [deferred changes to the exporter](plots.md#partial-csv-exports). Use the [console and R instructions](plots.md#reproduce-the-figures) for Figures 5–6. The [WinForms graph](plots.md#winforms-graph) is a separate two-pole demonstration.

## Using the library

- **Breaking API changes.** See the [migration notes](../README.md#cartpolephysics) and [state layout and units](terminology.md#state). Integrators accept `Memory<T>` and expose a live, writable `Span<T>`. Supply exactly four elements for one pole or six for two. Use finite, positive [masses and pivot-to-centre distances](terminology.md#inputs-and-parameters).
- **Check the timestep.** [Each update](physics.md#one-update) holds the force constant. In the damped, unforced [Table 4 experiment](experiments.md#energy-in-figure-5), Euler at the default 0.01 s step added energy over 15 s. For routine simulation §6.3 recommends Heun or RK4 and a comparison at a smaller step.

## Checking the results

Use [`--table5`](experiments.md#table-5) for §6.2. It checks the unwrapped pole angle at every candidate step end. [`--analyse`](experiments.md#why-the-older-search-differs) runs the older final-angle search and the [§6.4 precision comparison](experiments.md#precision-comparison).

The [Windows checks](../AGENTS.md#checks-from-the-repository-root) passed in Debug and Release at `0ca4da5` on 30 December 2026, including all 117 tests. See the [verification record](verification.md#windows-builds-and-tests) for the test breakdown, console results and figure checks.
