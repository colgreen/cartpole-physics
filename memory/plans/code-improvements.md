# Code improvements after the generic maths refactor

**Proposed on 30 December 2026.** The starting point was `a3cf0a2`. [Item 3 (`T.SinCos`)](../physics.md#generic-maths-for-float-and-double) and [item 6 (energy conservation tests)](../experiments.md#energy-conservation-without-damping) are complete. Four proposals remain open for review. Keep the [one-pole and two-pole equations](../physics.md#equations-of-motion) separate so they remain easy to compare with the paper.

**Suggested next steps.** Decide whether constructors should reject oversized state arrays. Constructor validation and nullable reference types can be considered independently. The other items can follow in any order.

## 1. Validate constructor arguments

The [state contract](../terminology.md#state) specifies four entries for one pole and six for two. In Release, short arrays fail on the first update. Euler accepts extra entries, while Heun and RK4 reject them.

Reject null `state` and `equations` arguments in the two base constructors. I recommend enforcing the exact length there too. This would change behaviour for Euler callers that pass a larger buffer.

Test null, short, exact and oversized inputs in Release. Check that valid calls still update the caller’s original array in place.

## 2. Expose named state properties

Add read-only properties such as `CartPosition`, `CartVelocity`, `PoleAngle` and `PoleAngularVelocity` alongside the mutable `State` array. Use numbered names for the two poles. Read directly from the array so there is only one copy of each value.

Try the properties in the [graph sampler](../../src/CartPoleWinForms/GraphSimulation.cs) and [paper analysis](../../src/CartPoleConsole/PaperAnalysis.cs). Check the [indices and units](../terminology.md#state) after both a direct array edit and an update.

## 4. Simplify console CSV generation

In [Program.cs](../../src/CartPoleConsole/Program.cs), use one method choice to select both the integrator and the filename. Stream time and angle directly to the CSV, preserving the release sample, every step end, filenames and number formats.

Only one of the four [recorders](../plots.md#console-sampling-options) is reachable from the command line. Decide whether to retain the other three as examples before removing unused code. Compare all six CSVs and both plots in a [fresh output directory](../plots.md#reproduce-the-figures).

## 5. Enable nullable reference types

Enable `<Nullable>enable</Nullable>` across the five [solution](../../src/CartPolePhysics.sln) projects. The [trial build](../map.md) was warning-free. Rebuild without a command-line override and check that all projects remain warning-free. Keep runtime checks for callers that can still pass null.

## Verification

Run the [Windows build and both test suites](../../AGENTS.md#checks-from-the-repository-root) for each change. For physics changes cover both pole counts, `float` and `double`, and all affected methods. For changes affecting the single-pole calculations or paper results, compare `--table5` and `--analyse` with the [recorded results](../experiments.md), including the adjacent failures for Table 5.
