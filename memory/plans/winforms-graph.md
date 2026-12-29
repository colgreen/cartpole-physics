# WinForms sampling and graph

**Proposed** · No implementation agreed.

The [timing and scale checks](../plots.md#winforms-graph) show how the graph can mislead viewers about when and how far the cart moves.

## First decision

Choose whether to keep the cart velocity recorded by [Form1](../../src/CartPoleWinForms/Form1.cs), show the pole angular velocity named in the [README](../../README.md#cartpolewinforms), or include both. For angular velocity, choose one or both poles and record the corresponding [state entries](../terminology.md#state).

## Suggested order if taken up

1. Check times first because every curve uses them. Record the initial state once, then each updated state at its step end. Check for 1,501 points, the release angles at 0 s, the first updated angle at 0.01 s and the state after 1,500 updates at 15 s.
2. Give each chosen unit its own labelled scale or panel. Check the full ranges against the recorded values and inspect the initial view on Windows. Align the README with the agreed display.
3. Run the [build and tests](../../AGENTS.md#checks-from-the-repository-root). Check the time and series mapping separately from the [damping tests](../physics.md#what-the-tests-establish).

The paper figures use a separate [console and R path](../plots.md#reproduce-the-figures). This proposal leaves the physics, paper results and website unchanged.
