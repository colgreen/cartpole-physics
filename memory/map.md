# Project map

See the [summary](summary.md) for current work and [AGENTS.md](../AGENTS.md#checks-from-the-repository-root) for commands. To reproduce a result, check the [paper revision](#paper-and-review-records) and [earlier commit references](#earlier-commit-references).

## Library

| Subject | Start here | Code and tests |
| --- | --- | --- |
| Model and precision | [Namespaces and type arguments](terminology.md#pole-count-and-precision) and [generic maths](physics.md#generic-maths-for-float-and-double) | [One pole](../src/CartPolePhysics/SinglePole/) and [two poles](../src/CartPolePhysics/DoublePole/) |
| State, signs and units | [Indices, properties and slices](terminology.md#state) | [One-pole state](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs) and [two-pole state](../src/CartPolePhysics/DoublePole/CartDoublePolePhysics.cs) |
| State storage and performance | [Storage checks](terminology.md#state-storage-checks), [x64 inlining](terminology.md#what-changed-in-the-generated-x64) and [cost of named access](terminology.md#cost-of-named-access) | [Length check](../src/CartPolePhysics/StateValidation.cs) and [state tests](../src/CartPolePhysics.Tests/StateTests.cs) |
| Physical parameters | [Masses, distances and damping](terminology.md#inputs-and-parameters) and [checks at construction](code-review.md#mass-and-distance-checks) | [Validation](../src/CartPolePhysics/ParameterValidation.cs) and [argument tests](../src/CartPolePhysics.Tests/EquationParameterTests.cs) |
| Force and acceleration | [Equations (48)–(51)](physics.md#equations-of-motion), [worked checks](physics.md#worked-checks) and [shared output variables](code-review.md#two-outputs-sharing-a-variable) | [One pole](../src/CartPolePhysics/SinglePole/CartSinglePoleEquations.cs) and [two poles](../src/CartPolePhysics/DoublePole/CartDoublePoleEquations.cs) |
| Cart and hinge damping | [Unequal hinges](physics.md#unequal-hinges), [opposite pole directions](code-review.md#two-pole-damping-tests) and [cart drag](code-review.md#two-pole-cart-drag) | [One-pole tests](../src/CartPolePhysics.Tests/SinglePoleDampingTests.cs) and [two-pole tests](../src/CartPolePhysics.Tests/DoublePoleDampingTests.cs) |
| Integration | [Euler, Heun and RK4](physics.md#one-update), [derivatives](physics.md#sharing-the-derivative-calculation) and [alternating forces](physics.md#alternating-force-check) | [RK4 stages](../src/CartPolePhysics/DoublePole/CartDoublePolePhysicsRK4.cs), [trial states](../src/CartPolePhysics/ElementwiseMath.cs) and [default timestep tests](../src/CartPolePhysics.Tests/DoublePoleTimestepTests.cs) |
| Checking the integrators | [Constant acceleration and centre of mass](physics.md#independent-checks-for-the-integrators), [energy](experiments.md#energy-conservation-without-damping) and [independent dynamics check](verification.md#independent-dynamics-check) | [Slice and convergence tests](../src/CartPolePhysics.Tests/IntegratorTests.cs) |

## Experiments and plots

| Subject | Start here | Code and tests |
| --- | --- | --- |
| `--table5` · §6.2 | [Table 4 inputs](experiments.md#common-inputs), [passing and failing counts](experiments.md#table-5) and [RK4 reference rounding](experiments.md#reference-check) | [Console analysis](../src/CartPoleConsole/PaperAnalysis.cs) and [threshold tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L79-L112) |
| `--analyse` | [July endpoint search](experiments.md#why-the-older-search-differs), [§6.4 precision comparison](experiments.md#precision-comparison) and [earlier Euler check](experiments.md#earlier-euler-precision-check) | [Precision calculation](../src/CartPoleConsole/PaperAnalysis.cs#L176-L205) and [report tests](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L13-L77) |
| Figures 5–6 | [CSV and R workflow](plots.md#reproduce-the-figures), [partial exports](plots.md#partial-csv-exports) and [Euler energy check](experiments.md#energy-in-figure-5) | [Method and filename selection](../src/CartPoleConsole/Program.cs), [command-line tests](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs) and [data, scripts and plots](../r-ggplot2/) |
| Streaming samples and CSV | [Recording in both precisions](plots.md#console-sampling-options) and [example setups](plots.md#recorder-examples) | [One pole](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs), [two poles](../src/CartPoleConsole/DoublePole/CartDoublePoleSimulator.cs) and [CSV tests](../src/CartPolePhysics.Tests/ConsoleSimulationTests.cs) |
| Sample times | [Rounding and duration](plots.md#sample-times) and [recorder limits](code-review.md#recorder-limits) | [Step count](../src/CartPoleConsole/SimulationSampling.cs) and [sampling tests](../src/CartPolePhysics.Tests/SimulationSamplingTests.cs) |
| WinForms simulation | [Two-pole setup](plots.md#winforms-graph) and [sample times](plots.md#graph-samples) | [Sampler](../src/CartPoleWinForms/GraphSimulation.cs) and [sampling test](../src/CartPolePhysics.Tests/GraphSimulationTests.cs) |
| WinForms display | [Curves and scales](plots.md#curves-and-scales) and [rectangle zoom and undo](plots.md#rectangle-zoom) | [Form](../src/CartPoleWinForms/Form1.cs) and [Windows tests](../src/CartPoleWinForms.Tests/GraphScaleTests.cs) |

## C# reviews

- [Review status](code-review.md#review-status) covers both reviews, agreed fixes and the deferred exporter change. See [commands and formatting](code-review.md#console-arguments-and-output), [regression tests](code-review.md#regression-tests) and [input limits](code-review.md#parameter-and-sampling-limits).
- [Verification](verification.md) gives [Windows build and test results](verification.md#windows-builds-and-tests), [console and figure checks](verification.md#console-and-figures) and [independent physics checks](verification.md#physics-checks-outside-the-test-suite).

## Build settings

See [project settings](verification.md#project-settings) for [XML documentation](verification.md#xml-documentation), [nullable reference types](verification.md#nullable-reference-types) and [build diagnostics](verification.md#build-diagnostics). Only the library is packable.

For [Redzen.CartPolePhysics 1.0.0](https://www.nuget.org/packages/Redzen.CartPolePhysics/1.0.0), see the [install command and example](../README.md#cartpolephysics) and [package naming and verification](verification.md#nuget-package).

## Paper and review records

Use the [7 December 2026 revision](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html) at `sharpneat-web` commit `c4050ce` for the checks here. The paper links back to [the console instructions at `33e1f7d`](https://github.com/colgreen/cartpole-physics/blob/33e1f7d7de5d687b2e76be3f9c40690b53bf2575/README.md#reproduce-table-5), before the damping tests were added.

**Check the revision date and Table 5 caption.** On 30 December 2026 the [published page](https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html) showed the December revision and checked every step end. A cached copy at the same URL showed only the January 2020 date and checked the final angle. The [July 2026 endpoint search](experiments.md#why-the-older-search-differs) also checks the final angle but has its own reference and results.

| Paper section | What it covers | Local guide |
| --- | --- | --- |
| [§§3.8–4](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L1330-L1882) | Independent hinges and uniform rods | [Inertia and model assumptions](physics.md#equations-of-motion) |
| [§5](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L1883-L2093) | Equations (48)–(51) and Tables 2–3 | [State](terminology.md#state) and [parameters](terminology.md#inputs-and-parameters) |
| [§6.2](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2137-L2274) | Tables 4–5, Figures 5–6 and energy | [Step counts](experiments.md#table-5), [plots](plots.md#reproduce-the-figures) and [energy gains](experiments.md#energy-in-figure-5) |
| [§6.3](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2275-L2436) | Integration with prescribed forces or held commands | [One update](physics.md#one-update) and [worked checks](physics.md#worked-checks) |
| [§6.4](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2437-L2454) | Single versus double precision | [Measurements](experiments.md#precision-comparison) and [report tests](experiments.md#precision-report-tests) |

- The website review lists [invariants](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/cart-pole-equations.md#invariants-for-future-edits) and [numerical checks](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/cart-pole-equations.md#numerical-reproduction). Its link to the November plan no longer works at `c4050ce`. The [saved November findings](https://github.com/colgreen/sharpneat-web/blob/354135fc73c3081e6a559a145418c98618fe8a62/memory/plans/cart-pole-fresh-review-2026-11-28.md?plain=1#L15-L37) explain why Table 5 now checks the angle at every step end.
- The [dated decisions](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md) explain notation, inertia and per-pivot damping. Older entries use earlier figure numbers. The [sources](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/sources.md) document the historical comparisons in Appendices C–E.

## Earlier commit references

Some measurements cite the original commits on `lode-working-v2`. The commits below record how those changes entered the current history. Each has the same Git tree as the **last** original commit in its row. Earlier commits in the row can describe intermediate versions unavailable in a fresh clone.

| Current history | Original commits in order | Subject |
| --- | --- | --- |
| `24c33ac` | `e7a3045`, `8b148a1` | Lode Working revision 2 and paper checks |
| `4ddbdd8` | `cf00313`, `16883a3` | WinForms timing and panels |
| `c03cd6e` | `43f71f8`, `5e70bc8`, `d1492e3`, `57be734` | API notes, timestep, Figure 6 and integrator checks |
| `a8ffba5` | `a3cf0a2`, `0c0fa46`, `fa9f657`, `a3ac891` | Generic maths, `SinCos` and energy tests |
| `249267b` | `509d2d3`, `c204287`, `d725f79` | State slices, nullability and named properties |
| `26c62d3` | `6fd1c48` | Streaming console recorders |
