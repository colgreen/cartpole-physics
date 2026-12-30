# Terminology and units

## Pole count and precision

Under [CartPolePhysics](../src/CartPolePhysics/), the namespace selects the model and the type argument selects the arithmetic. For example, `CartDoublePolePhysicsRK2<float>` advances two poles with Heun’s method in single precision. `CartSinglePolePhysicsRK4<double>` advances one pole with RK4 in double precision.

Earlier versions used the namespace suffixes `.DoublePrecision` and `.SinglePrecision`. Drop the suffix, add `<double>` or `<float>` respectively to the class name and rebuild callers for the [new state signatures](#live-state-and-snapshots).

## State

The [one-pole state](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs) has four entries. The [two-pole state](../src/CartPolePhysics/DoublePole/CartDoublePolePhysics.cs) appends a second angle and angular velocity. Each pole pivots directly on the cart. Both angles are measured from upright, independently of each other.

| Index | Quantity | One-pole property | Two-pole property | Unit and positive direction |
| --- | --- | --- | --- | --- |
| 0 | Cart position `x` | `CartPosition` | `CartPosition` | m, right |
| 1 | Cart velocity `xv` | `CartVelocity` | `CartVelocity` | m/s, right |
| 2 | Pole angle `theta` | `PoleAngle` | `Pole1Angle` | rad, clockwise |
| 3 | Angular velocity `thetav` | `PoleAngularVelocity` | `Pole1AngularVelocity` | rad/s, clockwise |
| 4 | Pole angle `theta2` | — | `Pole2Angle` | rad, clockwise |
| 5 | Angular velocity `thetav2` | — | `Pole2AngularVelocity` | rad/s, clockwise |

An angle of 0 is upright, π/2 points right and π points down. **Unwrapped** means that a full turn changes the recorded angle by 2π. This matters when subtracting two angles in [Table 5](experiments.md#table-5).

### Live state and snapshots

The integrator retains the supplied `Memory<T>` or allocates a zero-filled array. `State` returns a [writable span](https://learn.microsoft.com/en-us/dotnet/api/system.memory-1.span?view=net-10.0) over those elements. Derived classes use `State` in place of the former `_state` array. Named properties read and write the same slots. Each `Update` takes the span once and changes it in place.

- Pass a whole array directly. [The conversion is implicit](https://learn.microsoft.com/en-us/dotnet/api/system.memory-1.op_implicit?view=net-10.0). Assign a collection expression to a typed array first.
- For part of a buffer, pass `buffer.AsMemory(offset, 4)` or `buffer.AsMemory(offset, 6)`. [`CalcAccelerations`](physics.md#equations-of-motion) reads a `ReadOnlySpan<T>`. Pass `physics.State` or use `AsSpan` with the same offset and length.
- Keep [borrowed storage](https://learn.microsoft.com/en-us/dotnet/standard/memory-and-spans/memory-t-usage-guidelines) valid until you finish using the simulation and any views. Use `physics.State.ToArray()` for a snapshot. Taking a range of an array such as `buffer[..4]` also copies the elements.

**Pass exactly four or six entries.** Both the constructors and `CalcAccelerations` [check the view length](../src/CartPolePhysics/StateValidation.cs) in all builds. Short, oversized and empty views throw `ArgumentException` for `state`. This includes a null array converted to empty memory. Passing null for `equations` throws `ArgumentNullException`.

For repeated access in a loop, take `physics.State` once. Each named state property access obtains another span. See the [measurements](#cost-of-named-access).

## Inputs and parameters

These names link [§5, Tables 2–3](map.md#paper-and-review-records) to the [equations](physics.md#equations-of-motion) and [integrators](physics.md#one-update).

| Code | Meaning | Units |
| --- | --- | --- |
| `Tau` (τ) | Duration of one integration step | s |
| `f` | Horizontal force held throughout `Update(f)`, positive right | N |
| `g` | Magnitude of gravitational acceleration | m/s² |
| `m_c` | Cart mass including any wheels | kg |
| `m`, `m2` | Pole masses in order | kg |
| `m_t`, `m_sigma` | Total mass (paper’s `m_tot`) for one and two poles respectively | kg |
| `r`, `r2` | Distance from each pivot to its pole’s centre of mass | m |
| `b_c` | Opposing force per unit cart velocity | N s/m |
| `b_p` or `b_p1`, `b_p2` | Opposing moment per unit angular velocity at each hinge | N m s/rad |
| `xa` | Cart acceleration, positive right | m/s² |
| `thetaa` or `thetaa1`, `thetaa2` | Angular accelerations, positive clockwise | rad/s² |

**Pass half the full length** (`r = L/2`) for a uniform rod hinged at one end. A positional call from before `894826e` can still compile while passing the full length to the single-pole constructor, doubling the intended distance.

The [equation constructors](code-review.md#mass-and-distance-checks) require finite, positive masses and pivot distances. They leave gravity and damping unchecked. The model assumes nonnegative linear damping. The library leaves timestep choice to the caller. The [console recorders](plots.md#sample-times) require a finite, positive timestep.

## State storage checks

The [state tests](../src/CartPolePhysics.Tests/StateTests.cs) check named properties against an offset slice in both precisions, including unwrapped angles, edits through the array and span, and reads after an update.

Colin chose [exact slices](physics.md#what-the-tests-establish) on 30 December 2026. At `a3ac891`, short arrays failed only on update. Euler and `CalcAccelerations` ignored extra elements, but Heun and RK4 failed when [forming a trial state](../src/CartPolePhysics/ElementwiseMath.cs).

### Zero-force comparison

These local Windows x64 Release checks compare [`509d2d3` with `a3ac891`](map.md#earlier-commit-references) using SDK 11.0.101 and the same `net10.0` build on .NET 10.0.16 and 11.0.1. For the second runtime, use `dotnet exec --fx-version 11.0.1` and verify `Environment.Version` in the process.

For the [7 December 2026 paper, §5 equations (48)–(51) and §6.3 methods](map.md#paper-and-review-records), use the [default parameters](physics.md#equations-of-motion), zero force, the first pole horizontal to the right and the second down if present. Release from rest at the origin. Compare a slice starting at index two with a separate array. For both pole counts, both precisions and all three methods, every state value matched bit for bit within each runtime at release and after each 0.001 s step through 15 s. The two entries on either side stayed unchanged. Both [console reports](experiments.md) matched the original .NET 10 output on both runtimes.

**Custom memory.** A `MemoryManager<T>` supplied a slice without exposing its array. All 18 state-taking constructors in each precision worked without requesting a span. Each update requested one. On both runtimes the [alternating-force check](physics.md#alternating-force-check) matched `a3ac891` bit for bit at every step with neighbours intact.

**Allocation.** With preallocated state, `GC.GetAllocatedBytesForCurrentThread()` over 5,000 constructions per case showed 8 extra bytes per instance over array storage, or 16 for `float` RK4. Warmed updates allocated no managed memory.

### What changed in the generated x64

Both models mark `CalcAccelerations` with `AggressiveInlining`. Inlining kept Euler’s accelerations in registers and reduced median time per step in all 12 cases on both runtimes. RK4 duplicates the calculation across four stages, increasing code size. A [separate method](../src/CartPolePhysics/StateValidation.cs) keeps exception construction out of those stages.

These local `double` medians compare identical memory and validation with and without the hint. Use the [zero-force inputs and runtimes](#zero-force-comparison) with default tiering. Warm each case for 450 ms, then rotate cases over 48 rounds of 15,000 updates, resetting outside the loop. Sizes cover Tier 1 `Update` alone (`DOTNET_JitDisasm="Run* Update CalcAccelerations"`). Results depend on the caller, JIT and hardware.

| Runtime | Method | ns/step without hint | ns/step with hint | Bytes without hint | Bytes with hint |
| --- | --- | ---: | ---: | ---: | ---: |
| 10.0.16 | One-pole Euler | 22.35 | 18.39 | 372 | 574 |
| 10.0.16 | Two-pole RK4 | 179.40 | 152.64 | 2,644 | 4,172 |
| 11.0.1 | One-pole Euler | 22.34 | 18.27 | 372 | 559 |
| 11.0.1 | Two-pole RK4 | 179.32 | 151.77 | 2,570 | 4,063 |

## Cost of named access

The JIT inlined the properties, but each access still fetched a span. A counting `MemoryManager<double>` saw four `GetSpan()` calls for four named reads or writes and one for four reads through a local span. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) keeps a live span in its loops. The [graph sampler](plots.md#winforms-graph) uses names to distinguish the poles.

In Windows x64 Release checks on a Ryzen 7 PRO 5750GE, [`d725f79` and `c204287`](map.md#earlier-commit-references) matched bit for bit for all 12 [zero-force cases](#zero-force-comparison) at release and every step end. Slice neighbours stayed intact. Adding the properties caused no consistent slowdown over 64 rounds of 15,000 updates in each order on either runtime.

For repeated access, use a non-inlined helper to sum slots 0, 1, 2 and 4 of an array-backed two-pole state or write four consecutive integers. Warm up for 450 ms, then rotate variants over 84 rounds of 100,000 calls. These ranges cover median ns per call on .NET 10.0.16 and 11.0.1 with default tiering in both run orders.

| Operation | One local span | Repeated `State[i]` | Named properties |
| --- | ---: | ---: | ---: |
| Read and sum four `double` values | 2.42–2.57 | 4.68–4.84 | 4.68–4.84 |
| Write four `double` values | 2.68–3.12 | 4.90–5.01 | 4.92–5.23 |
