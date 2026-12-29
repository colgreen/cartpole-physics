# Cart-pole physics

This repository accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). The C# library advances a cart with one or two independently hinged poles under a horizontal force supplied by the caller. The examples study free motion and numerical error.

The [map](map.md) connects the paper, code, tests and data. Start with [terminology and units](terminology.md) when reading the equations or passing a state array.

## Current position

**Proposed** — [WinForms sampling and graph](plans/winforms-graph.md). No implementation has been agreed. The first decision is whether to show cart velocity, pole angular velocity or both.

- **The [WinForms graph](plots.md#winforms-graph) labels states one step early and its scales hide movement.** Its curves differ from the README description. The paper figures come from the console and R scripts.
- **Use `--table5` for the [7 December 2026 paper](map.md#paper-and-review-records).** It checks every step end and finds 1,053 Heun steps. The [older search in `--analyse`](experiments.md#why-the-older-search-differs) checks only the final angle and accepts 426.
- **Timestep choice matters.** With damping and no applied force, Euler at the default 0.01 s step added 0.43918 J over 15 s in the Table 4 experiment. For routine use the paper recommends Heun or RK4 and a [check at a smaller step](experiments.md#energy-in-figure-5).

On 29 December 2026 the [Windows Release build](../AGENTS.md#checks-from-the-repository-root) at `e7a3045` succeeded and all four [hinge damping cases](physics.md#what-the-tests-establish) passed. The console reproduced [Table 5, its adjacent failures and the precision comparison](experiments.md). All six CSVs and both [paper figures](plots.md#reproduce-the-figures) matched the tracked results.
