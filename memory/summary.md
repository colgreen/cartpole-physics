# Cart-pole physics

This repository accompanies Colin D. Green’s [Equations of Motion for the Cart and Pole Control Task](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html). Given a horizontal force, the C# library advances a cart with one or two independently hinged poles. A caller supplies the force. The examples study free motion and numerical error.

The [map](map.md) connects the paper, code, tests and data. Start with [terminology and units](terminology.md) when reading the equations or passing a state array.

## Current position

At setup on 19 December 2026, the code at `2dce084` built in Release on Windows. All four [hinge damping cases](physics.md#what-the-tests-establish) passed. The console reproduced [Table 5 and the precision comparison](experiments.md), and the six data files and both [paper figures](plots.md) matched the checked-in results. The [source record](map.md#paper-and-review-records) identifies the paper revision used.

- **Timestep choice matters.** In the damped, unforced Table 4 experiment, forward Euler at the base class default of 0.01 s added 0.43918 J over 15 s. For routine simulation the paper recommends Heun or RK4 and a [check at a smaller step](experiments.md#energy-in-figure-5).
- **Use `--table5` for the current paper.** [Checking only the final angle](experiments.md#why-the-older-search-differs) accepts 426 Heun steps. The current search checks every step end and finds 1,053.
- **The [WinForms graph](plots.md#winforms-graph) labels states one step early and its scales hide movement.** Its series also differ from the README description. The paper figures come from the console and R scripts.

No implementation work or next task has been agreed. **Proposed** — [WinForms sampling and graph](plans/winforms-graph.md) addresses the timing and display findings together. The intended curves remain an open question.
