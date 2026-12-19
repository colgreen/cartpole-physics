# Reproducing the paper’s numerical results

[Program.Main](../src/CartPoleConsole/Program.cs) sends `--table5` to `PaperAnalysis.RunTable5` and `--analyse` to `PaperAnalysis.Run`. Both calculate fresh trajectories in memory. The [CSV and plot workflow](plots.md) is independent. For commands see [AGENTS.md](../AGENTS.md#checks-from-the-repository-root).

## Common inputs

In [§6.2 of the paper](map.md#paper-and-review-records), the pole starts at rest pointing horizontally to the right. Start at `[0, 0, π/2, 0]`, use zero applied force throughout, and simulate 15 seconds. Table 4 specifies a 1 kg cart and a 0.1 kg rod of length 1 m. Use `r = 0.5` m, `g = 9.8` m/s², `b_c = 0.1` N s/m and `b_p = 0.001` N m s/rad.

[RunTable5](../src/CartPoleConsole/PaperAnalysis.cs) supplies the six physical parameters explicitly. The CSV generator and `--analyse` rely on [equation defaults](../src/CartPolePhysics/SinglePole/DoublePrecision/CartSinglePoleEquations.cs). Changing the defaults would change those runs while leaving Table 5’s inputs fixed. The callers set the starting angle.

## Table 5

The [README command](../README.md#reproduce-table-5) reproduces the [7 December table and search](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/public/research/cart-pole/cart-pole-equations.html#L2229-L2272).

1. Save the initial angle and 15,000 double-precision RK4 updates at 0.001 s. This recreates the reference series plotted in Figure 6.
2. Run each candidate for `N` steps of `15/N` seconds. At step end `i`, [MeasurePeakAngleError](../src/CartPoleConsole/PaperAnalysis.cs) locates the reference at grid position `i × 15000 / N` using integer quotient and remainder. It interpolates the angle linearly between saved points where necessary.
3. Take the largest absolute difference in [unwrapped angles](terminology.md#state) over those step ends. A pass requires **strictly less than 0.01 rad**. Compare before rounding.
4. `FindPassingStepCount` doubles the count from 2 until a trial passes, then bisects the bracket until the passing and failing counts are adjacent.

On 19 December 2026 the Release run at `2dce084` reproduced all three counts and their coarser failures. These are the measured maxima in radians, rounded for display.

| Method | Passing N | Maximum at N | Failing N−1 | Maximum at N−1 |
| --- | ---: | ---: | ---: | ---: |
| RK4 | 168 | 0.00969372966 | 167 | 0.01000994175 |
| RK2 (Heun) | 1,053 | 0.00999880005 | 1,052 | 0.01001151334 |
| Euler | 1,203,384 | 0.00999999646 | 1,203,383 | 0.01000000478 |

The search establishes these adjacent results. It skips many counts and cannot rule out every smaller passing count without a monotonicity argument. Its error measure covers only the angle at candidate step ends for this experiment. Other states, intermediate times and controlled runs need their own checks.

**Reference check.** The paper reports about 7.3 × 10⁻¹¹ rad maximum difference between the 1 ms RK4 reference and a 5 µs RK4 run at shared times. Comparing every 1 ms update with 200 successive 5 µs updates locally gave 7.35 × 10⁻¹¹ rad. This measures agreement on the shared grid. It does not bound the interpolation error between grid points.

## Why the older search differs

The [July decisions](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/decisions.md#L26-L32) describe an endpoint experiment. The [later review record](https://github.com/colgreen/sharpneat-web/blob/c4050ce483a798b2437fd1e40a8d720232d484ae/memory/cart-pole-equations.md#numerical-reproduction) distinguishes it from the December table. Both are reproducible.

The first part of `--analyse` compares only the final angle with RK4 at 5 µs (3,000,000 steps, final angle 2.88964490844 rad). It prints candidate minus reference and tests the absolute value. It found 168 steps for RK4, 426 for Heun and 1,203,384 for Euler.

Heun with 426 steps finishes just inside the tolerance at −0.00978981 rad signed error. The peak absolute error earlier in the run was **0.01547142 rad at step 176** (about 6.197 s), exceeding the 0.01 rad limit.

To check the peak, interpolate the [recorded 1 ms RK4 angles](../r-ggplot2/theta-RK4-tau0_001.csv) at each of the 426 step ends using the [Table 5 procedure](#table-5). The `--table5` command generates its own reference in memory.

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
