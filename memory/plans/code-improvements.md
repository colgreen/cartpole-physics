# Code improvements after the generic maths refactor

**Proposed on 30 December 2026.** The starting point was `a3cf0a2`. Five items are complete. See [item 1 (state storage and validation)](../terminology.md#state), [item 2 (writable state properties)](../terminology.md#cost-of-named-access), [item 3 (`T.SinCos`)](../physics.md#generic-maths-for-float-and-double), [item 5 (nullable reference types)](../map.md#nullable-reference-types) and [item 6 (energy conservation tests)](../experiments.md#energy-conservation-without-damping).

Keep the [one-pole and two-pole equations](../physics.md#equations-of-motion) separate so they remain easy to compare with the paper.

## 4. Simplify console CSV generation (proposed)

In [Program.cs](../../src/CartPoleConsole/Program.cs), use one method choice to select both the integrator and the filename. Stream time and angle directly to the CSV, preserving the release sample, every step end, filenames and number formats.

Only one of the four [recorders](../plots.md#console-sampling-options) is reachable from the command line. Decide whether to retain the other three as examples before removing unused code. Compare all six CSVs and both plots in a [fresh output directory](../plots.md#reproduce-the-figures).

## Verification

Run the [Windows build and both test suites](../../AGENTS.md#checks-from-the-repository-root) for each change. For physics changes cover both pole counts, `float` and `double`, and all affected methods. For changes affecting the single-pole calculations or paper results, compare `--table5` and `--analyse` with the [recorded results](../experiments.md), including the adjacent failures for Table 5.
