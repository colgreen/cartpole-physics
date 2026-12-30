# WinForms sampling and graph

**Completed 29 December 2026.** See the [measurements and tests](../../plots.md#winforms-graph) and [launch instructions](../../../README.md#cartpolewinforms).

1. The [sampler](../../../src/CartPoleWinForms/GraphSimulation.cs) fix in [`cf00313`](../../map.md#earlier-commit-references) preserved the release and each step end independently of the choice of curves.
2. Colin chose to [keep cart velocity and correct the README](../../plots.md#curves-and-scales). A trial with three vertical axes in one plot showed the full ranges but made cart position hard to distinguish from the first pole angle. The [form](../../../src/CartPoleWinForms/Form1.cs) uses one panel per unit with a shared time axis.
3. The plan called for inspecting the initial Windows view. The [offscreen tests](../../../src/CartPoleWinForms.Tests/GraphScaleTests.cs) check every plotted point, the labels, full ranges and alignment after resizing. The [sampling test](../../../src/CartPolePhysics.Tests/GraphSimulationTests.cs) runs independently of Windows.

The physics and the [console and R workflow](../../plots.md#reproduce-the-figures) for the paper figures were unchanged. The [rectangle zoom and undo fix](../../plots.md#rectangle-zoom) followed on 30 December.
