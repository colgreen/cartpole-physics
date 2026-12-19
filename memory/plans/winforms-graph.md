# WinForms sampling and graph

**Proposed** · No implementation agreed.

The [demonstration](../plots.md#winforms-graph) labels every state 10 ms early. Its fixed scales exclude all cart velocities and most cart positions in the default run. This can give a misleading impression of when and how far the cart moves. Preserve the release sample and show each chosen quantity on a scale with the right units.

## First decision

Establish which velocities the demonstration is meant to show. The [README](../../README.md#cartpolewinforms) names pole angular velocity. [Form1](../../src/CartPoleWinForms/Form1.cs) records cart velocity. Retaining the sampled quantities would preserve the current simulation output. Following the README would require choosing one or both poles and recording angular velocity. The evidence leaves that choice open.

## Suggested order if taken up

1. Check times first because every curve uses them. Record the initial state once, then each updated state at its step end. Check for 1,501 points, the release angles at 0 s, the first updated angle at 0.01 s and the state after 1,500 updates at 15 s.
2. Give each chosen unit its own labelled scale or panel. Check the full ranges against the recorded values and inspect the initial view on Windows. Align the README with the agreed display.
3. Run the [build and tests](../../AGENTS.md#checks-from-the-repository-root) and check the time and series mapping separately. The existing damping tests exercise accelerations only.

The paper figures use a separate [console and R path](../plots.md#reproduce-the-figures). This proposal leaves the physics, paper results and website unchanged.
