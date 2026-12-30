# Cart-pole physics

This repository accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). The C# library advances a cart with one or two independently hinged poles under a horizontal force supplied by the caller. The examples study free motion and numerical error.

The [map](map.md) connects the paper, code, tests and data. Start with [terminology and units](terminology.md) when reading the equations or supplying a state.

## Current position

All agreed items from the [latest C# review](review-91ab1c4.md#review-status) and [earlier review](code-review.md) are complete. Tests now check [both default hinges with the poles pointing in opposite directions](review-91ab1c4.md#two-pole-damping-tests) and [the peak and signed final angle differences in `--analyse`](review-91ab1c4.md#precision-report-tests).

The [partial CSV export issue](review-91ab1c4.md#partial-csv-exports) is deferred. **Export to a fresh directory and check the exit code before plotting.**

The [recorders](plots.md#console-sampling-options) now validate the timestep, duration, step count and final time once at construction. The physics library still leaves timestep choice to the caller.

Both equations classes now [check masses and pivot distances](code-review.md#mass-and-distance-checks) once at construction. Values must be finite and positive. Callers can reuse one equations instance across simulations.

Two-pole `CalcAccelerations` now gives the correct second pole acceleration when the caller [reuses an output variable](code-review.md#two-outputs-sharing-a-variable).

The [console](plots.md#reproduce-the-figures) now supports `--help` and [rejects invalid arguments](code-review.md#console-arguments-and-output) before writing. **Valid exports still overwrite files with matching names.** The six paper files keep three decimal places for time. The [three extra examples](plots.md#console-sampling-options) use round-trip timestamps in `float` and `double`.

Both models expose [writable state properties](terminology.md#state). [JIT and timing checks](terminology.md#cost-of-named-access) found no consistent slowdown in `Update`. The paper analysis keeps a live span for repeated reads. All five projects enable [nullable reference types](map.md#nullable-reference-types).

**State API change.** Integrators accept [`Memory<T>` slices](terminology.md#state) and expose a live, writable `Span<T>`. Constructors and `CalcAccelerations` require exactly four or six elements. See the [migration notes](../README.md#cartpolephysics) and the [x64 cost of inlining](terminology.md#what-changed-in-the-generated-x64).

The [WinForms graph](plots.md#winforms-graph) shows both pole angles, cart position and cart velocity on three panels from release through 15 s. The panels now [stay aligned after rectangle zoom and undo](review-91ab1c4.md#rectangle-zoom). The paper figures use the separate console and R workflow.

[Generic maths](physics.md#generic-maths-for-float-and-double) shares the equations and integrators across `float` and `double`. Both models call `T.SinCos` once per pole angle. The [README](../README.md#cartpolephysics) describes the breaking namespace and type changes. [Independent integrator tests](physics.md#independent-checks-for-the-integrators) now check [energy conservation](experiments.md#energy-conservation-without-damping) alongside constant acceleration and horizontal centre of mass.

- **Use `--table5` for the [7 December 2026 paper](map.md#paper-and-review-records).** It checks every step end and finds 1,053 Heun steps. The [regression tests](code-review.md#regression-tests) directly check the six Table 5 cases. The [older search in `--analyse`](experiments.md#why-the-older-search-differs) checks only the final angle and accepts 426.
- **Timestep choice matters.** With damping and no applied force, Euler at the default 0.01 s step added 0.43918 J over 15 s in the Table 4 experiment. For routine use the paper recommends Heun or RK4 and a [check at a smaller step](experiments.md#energy-in-figure-5).

On 30 December 2026 the [Windows checks](../AGENTS.md#checks-from-the-repository-root) passed in Debug and Release, including all 117 tests of [the physics](physics.md#what-the-tests-establish), [console](plots.md#console-sampling-options) and [Windows graph](plots.md#winforms-graph). In earlier checks all 12 [simulation variants](code-review.md#mass-and-distance-checks) matched `07c68e0` bit for bit on .NET 10 and 11. The console reproduced [Table 5, its adjacent failures, the older search and the precision comparison](experiments.md). The [review](code-review.md#verification) also verified all six CSVs and both paper figures against the tracked files.
