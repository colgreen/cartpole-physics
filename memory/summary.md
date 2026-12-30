# Cart-pole physics

This repository accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). The C# library advances a cart with one or two independently hinged poles under a horizontal force supplied by the caller. The examples study free motion and numerical error.

The [map](map.md) connects the paper, code, tests and data. Start with [terminology and units](terminology.md) when reading the equations or passing a state array.

## Current position

Four proposals remain open for review in the [code improvements plan](plans/code-improvements.md). The first open question is whether to reject oversized state arrays at construction.

The [WinForms graph](plots.md#winforms-graph) work is complete. The app shows both pole angles, cart position and cart velocity on three aligned panels from release through 15 s. The paper figures use the separate console and R workflow.

[Generic maths](physics.md#generic-maths-for-float-and-double) shares the equations and integrators across `float` and `double`. Both models call `T.SinCos` once per pole angle. The [README](../README.md#cartpolephysics) describes the breaking namespace and type changes. [Independent integrator tests](physics.md#independent-checks-for-the-integrators) now check [energy conservation](experiments.md#energy-conservation-without-damping) alongside constant acceleration and horizontal centre of mass.

- **Use `--table5` for the [7 December 2026 paper](map.md#paper-and-review-records).** It checks every step end and finds 1,053 Heun steps. The [older search in `--analyse`](experiments.md#why-the-older-search-differs) checks only the final angle and accepts 426.
- **Timestep choice matters.** With damping and no applied force, Euler at the default 0.01 s step added 0.43918 J over 15 s in the Table 4 experiment. For routine use the paper recommends Heun or RK4 and a [check at a smaller step](experiments.md#energy-in-figure-5).

On 30 December 2026 the [Windows Release build](../AGENTS.md#checks-from-the-repository-root) succeeded and all 51 tests passed, including [the integrators, default timestep and hinge damping](physics.md#what-the-tests-establish), [sampling and the Windows display](plots.md#winforms-graph). All 12 [state traces](physics.md#sharing-the-derivative-calculation) matched the original library bit for bit. The console reproduced [Table 5, its adjacent failures, the older search and the precision comparison](experiments.md). All six CSVs matched the tracked data. Both [paper figures](plots.md#reproduce-the-figures) matched the tracked PNGs in filename and content.
