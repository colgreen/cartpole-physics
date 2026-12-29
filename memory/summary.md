# Cart-pole physics

This repository accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). The C# library advances a cart with one or two independently hinged poles under a horizontal force supplied by the caller. The examples study free motion and numerical error.

The [map](map.md) connects the paper, code, tests and data. Start with [terminology and units](terminology.md) when reading the equations or passing a state array.

## Current position

The [WinForms graph](plots.md#winforms-graph) work is complete. There are no active plans. The app shows both pole angles, cart position and cart velocity on three aligned panels from release through 15 s. The paper figures use the separate console and R workflow.

The code review found a gap in [independent integrator tests](physics.md#independent-checks-for-the-integrators). Covering it is the recommended first change. Other findings concern [state length in Release](terminology.md#state), [repeated RK calculations](physics.md#sharing-the-derivative-calculation) and [CSV recording](plots.md#console-sampling-options). The trials used disposable copies. No implementation has been agreed.

- **Use `--table5` for the [7 December 2026 paper](map.md#paper-and-review-records).** It checks every step end and finds 1,053 Heun steps. The [older search in `--analyse`](experiments.md#why-the-older-search-differs) checks only the final angle and accepts 426.
- **Timestep choice matters.** With damping and no applied force, Euler at the default 0.01 s step added 0.43918 J over 15 s in the Table 4 experiment. For routine use the paper recommends Heun or RK4 and a [check at a smaller step](experiments.md#energy-in-figure-5).

On 29 December 2026 the [Windows Release build](../AGENTS.md#checks-from-the-repository-root) succeeded and all 13 tests passed. These cover [the two-pole default timestep and hinge damping](physics.md#what-the-tests-establish), [sampling and the Windows display](plots.md#winforms-graph). The console reproduced [Table 5, its adjacent failures and the precision comparison](experiments.md). All six CSVs matched the tracked data. Both [paper figures](plots.md#reproduce-the-figures) matched the tracked PNGs in filename and content.
