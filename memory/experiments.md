# Reproducing the paper’s numerical results

[Program.Main](../src/CartPoleConsole/Program.cs) sends `--table5` to `PaperAnalysis.RunTable5` and `--analyse` to `PaperAnalysis.Run`. Both calculate fresh trajectories in memory. The [CSV and plot workflow](plots.md) is independent. For commands see [AGENTS.md](../AGENTS.md#checks-from-the-repository-root).

## Common inputs

For [§6.2, Table 4](map.md#paper-and-review-records), start at `[0, 0, π/2, 0]` (at rest, pole pointing right) and apply zero force for 15 s. Use a 1 kg cart, a 0.1 kg rod of length 1 m, `r = 0.5` m, `g = 9.8` m/s², `b_c = 0.1` N s/m and `b_p = 0.001` N m s/rad.

[RunTable5](../src/CartPoleConsole/PaperAnalysis.cs) fixes all six physical parameters explicitly. Changes to the [double-precision defaults](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePoleEquations.cs) affect CSV generation and `--analyse`. The precision comparison also depends on the [single-precision defaults](../src/CartPolePhysics/SinglePole/SinglePrecision/CartSinglePoleEquations.cs).

## Table 5

The [README command](../README.md#reproduce-table-5) reproduces the [7 December table and search](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2229-L2272).

1. Save the initial angle and 15,000 double-precision RK4 updates at 0.001 s. This recreates the reference series plotted in Figure 6.
2. Run each candidate for `N` steps of `15.0 / N` seconds. At step end `i`, [MeasurePeakAngleError](../src/CartPoleConsole/PaperAnalysis.cs) uses the quotient and remainder of `(long)i * 15000` divided by `N` to locate the reference and interpolate linearly between saved angles.
3. Take the largest absolute difference in [unwrapped angles](terminology.md#state) over those step ends. A pass requires **strictly less than 0.01 rad**. Compare before rounding.
4. `FindPassingStepCount` doubles the count from 2 until a trial passes, then bisects the bracket until the passing and failing counts are adjacent.

Local Release runs at `2dce084` and `e7a3045` gave these maximum absolute errors in radians, rounded for display.

| Method | Passing N | Maximum at N | Failing N−1 | Maximum at N−1 |
| --- | ---: | ---: | ---: | ---: |
| RK4 | 168 | 0.00969372966 | 167 | 0.01000994175 |
| RK2 (Heun) | 1,053 | 0.00999880005 | 1,052 | 0.01001151334 |
| Euler | 1,203,384 | 0.00999999646 | 1,203,383 | 0.01000000478 |

The search skips many counts, so the adjacent failures alone cannot rule out a smaller passing count. Other state variables, intermediate times and controlled runs need their own checks.

**Reference check.** For the [Table 4 inputs](#common-inputs), compare each 1 ms [RK4](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysicsRK4.cs) update with 200 successive 5 µs RK4 updates. The largest absolute angle difference at shared times was 7.35 × 10⁻¹¹ rad locally, at 15 s. The [website review](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/cart-pole-equations.md#numerical-reproduction) records 7.34 × 10⁻¹¹ rad and the paper reports about 7.3 × 10⁻¹¹ rad. The cause of the last-digit difference is unknown. Both measurements are far below 0.01 rad. Neither bounds the interpolation error between grid points.

## Why the older search differs

The first part of `--analyse` reproduces the [July endpoint experiment](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md?plain=1#L26-L32). It compares only the angle at 15 s with RK4 at 5 µs (3,000,000 steps, final angle 2.88964490844 rad). It prints candidate minus reference and tests the absolute value. It found 168 steps for RK4, 426 for Heun and 1,203,384 for Euler.

Heun with 426 steps finishes just inside the tolerance at −0.00978981 rad signed error. The [Table 5 procedure](#table-5) gives a peak absolute error of **0.01547142 rad at step 176** (about 6.197 s), above the 0.01 rad limit. To reproduce it, run [Heun](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysicsRK2.cs) at `15.0 / 426` s and interpolate the [recorded 1 ms RK4 angles](../r-ggplot2/theta-RK4-tau0_001.csv) at each step end.

## Precision comparison

The second part of `--analyse` runs the [float](../src/CartPolePhysics/SinglePole/SinglePrecision/) and [double](../src/CartPolePhysics/SinglePole/DoublePrecision/) versions of each method for 15,000 steps at nominal 0.001 s. `PrintPrecisionComparison` includes the initial angle in the maximum, then checks every step. These local results reproduce §6.4 to the reported precision.

| Method | Maximum absolute difference (rad) | Final float minus double (rad) |
| --- | ---: | ---: |
| Euler | 6.81e−5 | −5.64e−5 |
| Heun | 1.04e−5 | +4.14e−6 |
| RK4 | 4.12e−5 | +3.50e−5 |

This compares arithmetic precision for a fixed method and step. The difference can be small even when both runs share substantial integration error.

## Energy in Figure 5

The [Euler plot](../r-ggplot2/eulers-method.png) shows growing swings at 5 and 10 ms despite damping and zero input. To check §6.2, use the [Euler state](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePolePhysics.cs) at release and after `15/τ` calls to `Update(0)`. The CSV alone omits the velocities needed for energy.

For cart velocity `v` and pole angular velocity `w`, the centre of mass has velocities `vx = v + r w cos(θ)` and `vy = −r w sin(θ)`. With [body inertia](physics.md#equations-of-motion) `J = mr²/3`, compute the total energy in joules as

```text
E = (m_c v² + m (vx² + vy²) + J w²) / 2 + m g r cos(θ)
```

The local changes over 15 s were −0.13518 J at 1 ms, **+0.13349 J at 5 ms** and **+0.43918 J at 10 ms**. The gains match the [paper’s calculation](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2178-L2200). Damping removes energy and the applied force is zero, so the gains are numerical error. The base class defaults to 10 ms. For routine use §6.3 recommends Heun or RK4. Repeat with a smaller step and compare the relevant quantities at the same times before trusting a new configuration.
