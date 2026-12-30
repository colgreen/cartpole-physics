# Reproducing the paper’s numerical results

Use the [console commands](../AGENTS.md#checks-from-the-repository-root) from the repository root. Check the [paper revision and Table 5 caption](map.md#paper-and-review-records) before comparing counts. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) calculates fresh trajectories in memory and [prints invariant numbers](code-review.md#console-arguments-and-output). Neither command reads the [figure CSVs](plots.md#reproduce-the-figures).

| Report | Comparison | Times checked |
| --- | --- | --- |
| [`--table5`](#table-5) · §6.2 | Candidate angle against RK4 at 1 ms, interpolated | Every candidate step end through 15 s |
| [`--analyse`, first part](#why-the-older-search-differs) · July search | Candidate angle against RK4 at 5 µs | Only at 15 s |
| [`--analyse`, second part](#precision-comparison) · §6.4 | `float` and `double` angles for the same method | Release and every nominal 1 ms step end through 15 s |

Both searches require an absolute error strictly below 0.01 rad. The precision comparison reports differences without applying a pass threshold.

## Common inputs

For [§6.2, Table 4 of the 7 December 2026 paper](map.md#paper-and-review-records), use a 1 kg cart, a 0.1 kg rod of length 1 m, `r = 0.5` m, `g = 9.8` m/s², `b_c = 0.1` N s/m and `b_p = 0.001` N m s/rad. Start at [`[0, 0, π/2, 0]`](terminology.md#state) (at rest, pole pointing right) and apply zero force for 15 s.

[Table5Experiment](../src/CartPoleConsole/PaperAnalysis.cs) fixes all six physical parameters explicitly. CSV generation and the older endpoint search use the [single-pole defaults](../src/CartPolePhysics/SinglePole/CartSinglePoleEquations.cs) with `T = double`. The precision comparison uses those same defaults with both `float` and `double`.

## Table 5

The [README command](../README.md#reproduce-table-5) reproduces the [7 December table and search](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2229-L2272).

1. Save the initial angle and 15,000 double-precision RK4 updates at 0.001 s. This recreates the reference series plotted in Figure 6.
2. Run each candidate for `N` steps of `15.0 / N` seconds. At step end `i` (one plus the zero-based loop index), [MeasurePeakAngleError](../src/CartPoleConsole/PaperAnalysis.cs) uses the quotient and remainder of `(long)i * 15000` divided by `N` to locate the reference and interpolate linearly between saved angles.
3. Take the largest absolute difference in [unwrapped angles](terminology.md#state) over those step ends. A pass requires **strictly less than 0.01 rad**. Compare before rounding.
4. `FindPassingStepCount` doubles the count from 2 until a trial passes, then bisects the bracket until the passing and failing counts are adjacent.

These local `--table5` results at `0ca4da5` (Windows x64, Release, .NET 10.0.16) reproduce the six peak errors recorded at `2dce084` and [`e7a3045`](map.md#earlier-commit-references) to the digits shown. The paper gives the passing errors and identifies the adjacent failing counts.

| Method | Passing N | Peak at N (rad) | Failing N−1 | Peak at N−1 (rad) |
| --- | ---: | ---: | ---: | ---: |
| RK4 | 168 | 0.00969372966 | 167 | 0.01000994175 |
| RK2 (Heun) | 1,053 | 0.00999880005 | 1,052 | 0.01001151334 |
| Euler | 1,203,384 | 0.00999999646 | 1,203,383 | 0.01000000478 |

The [regression tests](code-review.md#table-5-tests) measure these six cases directly. Run `--table5` for the full search. Check both sides of the threshold before rounding, especially for Euler.

**Peak times.** A local check at `98794c2` in the same environment using the [1 ms RK4 CSV](../r-ggplot2/theta-RK4-tau0_001.csv) reproduced all six errors. The Euler and RK4 errors peaked at 15 s. The [Heun](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK2.cs) errors peaked at step 997 of 1,053 and step 996 of 1,052 (about 14.202 s in each run). Both Heun runs were inside the limit at 15 s.

The search skips many counts, so the adjacent failures alone cannot rule out a smaller passing count. Other state variables, intermediate times and controlled runs need their own checks.

### Reference check

**Reviewed 30 December 2026.** Floating-point rounding can account for the last digit of the RK4 reference comparison. Both evaluation orders below preserved all three Table 5 passes and their adjacent failures at the strict 0.01 rad threshold. Revisit this if the results change materially or new evidence emerges about the original calculation.

For the [Table 4 inputs](#common-inputs), compare each 1 ms [double-precision RK4](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK4.cs) update with 200 successive 5 µs updates. Take the largest absolute difference in unwrapped pole angle at the 15,001 shared times from release through 15 s. This check leaves interpolation error between grid points unmeasured.

The [website review](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/cart-pole-equations.md#numerical-reproduction) records 7.34 × 10⁻¹¹ rad. An [independent C# check on 6 December](https://github.com/colgreen/sharpneat-web/blob/1fb73f1fd0018fe4d46420f8ec50c5949f2e4e46/memory/plans/cart-pole-top-down-review-2026-12-06.md?plain=1#L19-L27) gives 7.344 × 10⁻¹¹ rad. Both round to the [7 December 2026 paper’s estimate in §6.2](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2253-L2256) of about **7.3 × 10⁻¹¹ rad**.

Locally, the [revision cited by the paper](map.md#paper-and-review-records) (`33e1f7d`) and `0ca4da5` gave bit-for-bit identical states at every step of both runs on Windows x64 (Release, .NET 10.0.16 and 11.0.1). The peak at 15 s was 7.351719 × 10⁻¹¹ rad. The coefficient rounds to 7.35 at two decimal places and **7.4** at one.

For a quick check at 15 s, subtract the last angle in the [1 ms CSV](../r-ggplot2/theta-RK4-tau0_001.csv) (2.8896449083681524 rad) from the 5 µs reference printed by `--analyse` (2.8896449084416695 rad) using `double` arithmetic. Establishing the maximum still requires the full comparison above.

In a copy of `33e1f7d`, changing only the final RK4 increment from `sum * (τ / 6)` to `(sum * τ) / 6` gave a peak of 7.344347 × 10⁻¹¹ rad at 15 s. Both use `sum = k1 + 2*k2 + 2*k3 + k4`. The [November review](https://github.com/colgreen/sharpneat-web/blob/354135fc73c3081e6a559a145418c98618fe8a62/memory/plans/cart-pole-fresh-review-2026-11-28.md?plain=1#L113-L124) used an independent implementation and does not specify the order.

## Why the older search differs

The first part of `--analyse` reproduces the [July 2026 endpoint experiment](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L26-L32). It compares only the angle at 15 s with RK4 at 5 µs (3,000,000 steps, final angle 2.88964490844 rad). It prints candidate minus reference and tests the absolute value. At `0ca4da5` the Release console found 168 steps for RK4, 426 for Heun and 1,203,384 for Euler.

For Heun the [Table 5 search](#table-5) returns 1,053 steps. The 426-step run finishes just inside the older limit at −0.00978981 rad signed error. Checking every step end against the 1 ms reference gives a peak absolute error of **0.01547142 rad at step 176** (about 6.197 s), above the 0.01 rad limit. To reproduce it, run [Heun](../src/CartPolePhysics/SinglePole/CartSinglePolePhysicsRK2.cs) at `15.0 / 426` s and interpolate the [recorded 1 ms RK4 angles](../r-ggplot2/theta-RK4-tau0_001.csv) at each step end.

## Precision comparison

The second part of `--analyse` runs each [single-pole method](../src/CartPolePhysics/SinglePole/) with the [Table 4 inputs](#common-inputs) in `float` and `double` for 15,000 nominal 0.001 s steps. [MeasurePrecisionDifference](../src/CartPoleConsole/PaperAnalysis.cs#L176-L205) pairs angles by step index because the two precisions round the timestep differently. [§6.4 of the 7 December 2026 paper](map.md#paper-and-review-records) describes measuring after every step. The code also includes release in the maximum, which leaves all three peaks unchanged. These local Release results at `0ca4da5` on .NET 10.0.16 match the paper to the digits shown.

| Method | Maximum absolute difference (rad) | Final float minus double (rad) |
| --- | ---: | ---: |
| Euler | 6.81e−5 | −5.64e−5 |
| Heun | 1.04e−5 | +4.14e−6 |
| RK4 | 4.12e−5 | +3.50e−5 |

This compares arithmetic precision for a fixed method and step. Both runs can share substantial integration error even when they agree closely.

### Earlier Euler precision check

The [6 December 2026 website review](https://github.com/colgreen/sharpneat-web/blob/1fb73f1fd0018fe4d46420f8ec50c5949f2e4e46/memory/plans/cart-pole-top-down-review-2026-12-06.md?plain=1#L19-L27) reports a separate .NET Framework check of §6.4 using `(float)Math.Sin`. It gives an Euler peak of 7.052e−5 rad and a final single-minus-double difference of −5.901e−5 rad.

In a local [repeat of §6.4](#precision-comparison) on Windows x64 (.NET 10.0.16, Release), replacing `MathF.Sin` with `(float)Math.Sin` in a copy of [`33e1f7d`](map.md#paper-and-review-records) left all 15,001 Euler angle samples unchanged. Replacing cosine as well gave the same result. The archived check does not give enough implementation detail to isolate the cause. The [current equations](../src/CartPolePhysics/SinglePole/CartSinglePoleEquations.cs) use `T.SinCos`.

### Precision report tests

The [formatting test](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L13-L36) supplies the signed difference itself. At `91ab1c4`, reversing the subtraction in `PrintPrecisionComparison` passed all 109 Release tests while reversing all three signs in `--analyse`. A trial caught this by running the whole report through [RunConsole](../src/CartPolePhysics.Tests/ConsoleArgumentTests.cs#L72-L92) and comparing it with separate simulations.

The [three tests added in `0ca4da5`](../src/CartPolePhysics.Tests/PaperAnalysisTests.cs#L38-L77) call `MeasurePrecisionDifference` directly to avoid the [endpoint search](#why-the-older-search-differs). They pair [recorder samples](../src/CartPoleConsole/SinglePole/CartSinglePoleSimulator.cs) by step index from separate runs of the named method in each precision. Both columns matched exactly before rounding on the same machine and runtime.

All three tests failed in each of two Release copies. One reversed the subtraction. The other replaced the running maximum with the final absolute difference.

## Energy in Figure 5

The [Euler plot](../r-ggplot2/eulers-method.png) shows growing swings at 5 and 10 ms despite damping and zero input. To check §6.2, use the [Euler state](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs) at release and after `15/τ` calls to `Update(0)`. The CSV alone omits the velocities needed for energy.

For cart velocity `v` and pole angular velocity `w`, the centre of mass has velocities `vx = v + r w cos(θ)` and `vy = −r w sin(θ)`. With [body inertia](physics.md#equations-of-motion) `J = mr²/3`, compute the total energy in joules as

```text
E = (m_c v² + m (vx² + vy²) + J w²) / 2 + m g r cos(θ)
```

At `0ca4da5` the local double-precision energy changes over 15 s were −0.13518 J at 1 ms, **+0.13349 J at 5 ms** and **+0.43918 J at 10 ms**. The gains match the [paper’s calculation](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2178-L2200). Damping removes energy and the applied force is zero, so the gains are numerical error. The base class defaults to 10 ms. For routine use §6.3 recommends Heun or RK4. Repeat with a smaller step and compare the relevant quantities at the same times before trusting a new configuration.

## Energy conservation without damping

The [integrator tests](../src/CartPolePhysics.Tests/IntegratorTests.cs) use the [free-motion inputs](physics.md#independent-checks-for-the-integrators) with zero force and zero damping. Under these conditions, [equations (48)–(51) of the 7 December 2026 paper](map.md#paper-and-review-records) conserve mechanical energy. Count the cart term in the [§6.2 formula above](#energy-in-figure-5) once and add each rod’s translational, rotational and potential energy. Use double precision to evaluate energy for both state types.

For each run, measure the largest `|E(t) − E(0)|` at 0.25, 0.5, 0.75 and 1 s. Halve the step from 0.125 s to 0.0625 s. The test limits both the fine-step drift and the ratio of coarse to fine drift. These local Windows x64 Release measurements use the library at `fa9f657` with .NET 10.0.16. The peaks are rounded to three significant figures. The bounds apply to both precisions for these inputs.

| Method | Poles | `double` coarse → fine (J) | `float` coarse → fine (J) | Fine limit (J) | Allowed ratio |
| --- | ---: | ---: | ---: | ---: | ---: |
| Euler | 1 | 0.0521 → 0.0260 | 0.0521 → 0.0260 | 0.03 | 1.5–2.5 |
| Euler | 2 | 0.150 → 0.0697 | 0.150 → 0.0697 | 0.08 | 1.5–2.5 |
| Heun | 1 | 5.06e−4 → 9.81e−5 | 5.06e−4 → 9.81e−5 | 1.5e−4 | 3–8 |
| Heun | 2 | 2.01e−3 → 3.28e−4 | 2.01e−3 → 3.28e−4 | 5e−4 | 3–8 |
| RK4 | 1 | 1.86e−5 → 1.18e−6 | 1.85e−5 → 1.29e−6 | 2e−6 | 8–32 |
| RK4 | 2 | 6.11e−5 → 3.24e−6 | 6.11e−5 → 3.28e−6 | 5e−6 | 8–32 |

Euler needs the most headroom because its drift falls roughly in proportion to the step. For Heun the largest error can move between sample times as the step changes. The ratio reached 6.15 for two poles. The chosen steps keep RK4 drift visible above single-precision rounding. In the same local check, halving the step from 1/64 to 1/128 s increased the measured `float` RK4 drift for both pole counts.

**What the energy test catches.** In a disposable copy, doubling the rod inertia about its centre changed the factor 3/4 to 3/5 in both equations classes. All 12 energy cases failed. Of the 24 constant-acceleration and centre-of-mass cases, only the two-pole Euler centre-of-mass cases failed.
