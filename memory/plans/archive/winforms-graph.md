# WinForms sampling and graph

**Completed 29 December 2026.** See the [measurements and tests](../../plots.md#winforms-graph) and [launch instructions](../../../README.md#cartpolewinforms).

1. Fix timing first, independently of which curves to display. The [sampler](../../../src/CartPoleWinForms/GraphSimulation.cs) in `cf00313` preserves release and each step end.
2. Keep cart velocity and correct the README, as agreed. A trial with three vertical axes in the same plot showed the full ranges but made it hard to distinguish cart position from the first pole angle. The [form](../../../src/CartPoleWinForms/Form1.cs) uses one panel per unit with a shared time axis.
3. Check every plotted point and inspect the initial Windows view. The [offscreen tests](../../../src/CartPoleWinForms.Tests/GraphScaleTests.cs) cover the labelled curves, full ranges and alignment after resizing. The sampling test remains independent of Windows.

The physics and the [console and R path](../../plots.md#reproduce-the-figures) for the paper figures were unchanged.
