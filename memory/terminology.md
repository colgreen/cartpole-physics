# Terminology and units

## Pole count and precision

Under [CartPolePhysics](../src/CartPolePhysics/), the namespace selects the model. The type argument selects the arithmetic. For example, `CartDoublePolePhysicsRK2<float>` in `CartPolePhysics.DoublePole` advances two poles with Heun's method in single precision. `CartSinglePolePhysicsRK4<double>` in `CartPolePhysics.SinglePole` advances one pole with RK4 in double precision.

The [README](../README.md#cartpolephysics) covers the changes to namespaces, constructors and `State`. Both [equations classes](physics.md#equations-of-motion) read a `ReadOnlySpan<T>` in `CalcAccelerations`.

## State

The [one-pole state](../src/CartPolePhysics/SinglePole/CartSinglePolePhysics.cs) has four entries. The [two-pole state](../src/CartPolePhysics/DoublePole/CartDoublePolePhysics.cs) appends a second angle and angular velocity. Each pole pivots directly on the cart. Both angles are measured from upright.

| Index | Quantity | One-pole property | Two-pole property | Unit and positive direction |
| --- | --- | --- | --- | --- |
| 0 | Cart position `x` | `CartPosition` | `CartPosition` | m, right |
| 1 | Cart velocity `xv` | `CartVelocity` | `CartVelocity` | m/s, right |
| 2 | Pole angle `theta` | `PoleAngle` | `Pole1Angle` | rad, clockwise |
| 3 | Angular velocity `thetav` | `PoleAngularVelocity` | `Pole1AngularVelocity` | rad/s, clockwise |
| 4 | Pole angle `theta2` | — | `Pole2Angle` | rad, clockwise |
| 5 | Angular velocity `thetav2` | — | `Pole2AngularVelocity` | rad/s, clockwise |

An angle of 0 is upright, π/2 points right and π points down. **Unwrapped** means that a full turn changes the recorded angle by 2π. This matters when subtracting two angles in [Table 5](experiments.md#table-5).

The integrator retains the `Memory<T>` supplied at construction. `State` returns a [writable span](https://learn.microsoft.com/en-us/dotnet/api/system.memory-1.span?view=net-10.0) over those same elements. Each named property reads and writes its slot directly. This lets an [object initialiser](../README.md#cartpolephysics) set just the desired components. Constructors without a state allocate a zero-filled array. Each `Update` takes the span once and changes it in place.

- For a whole array, pass the array directly. [The conversion is implicit](https://learn.microsoft.com/en-us/dotnet/api/system.memory-1.op_implicit?view=net-10.0).
- To keep several states in one buffer, pass `buffer.AsMemory(offset, 4)` or `buffer.AsMemory(offset, 6)`. For a single call to `CalcAccelerations`, pass `physics.State` or use `AsSpan` with the same offset and length.
- Keep [borrowed storage](https://learn.microsoft.com/en-us/dotnet/standard/memory-and-spans/memory-t-usage-guidelines) valid until you finish using the simulation and any views. Use `physics.State.ToArray()` for a snapshot. Taking a range of an array such as `buffer[..4]` also copies the elements.

**Pass exactly four or six entries.** Both the constructors and `CalcAccelerations` [check the view length](../src/CartPolePhysics/StateValidation.cs) in all builds. Short, oversized and empty views throw `ArgumentException` for `state`. This includes a null array converted to empty memory. Passing null for `equations` throws `ArgumentNullException`.

For repeated access in a loop, take `physics.State` once. Each separate property access obtains another span. See the [measurements](#cost-of-named-access).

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

The [equation constructors](code-review.md#mass-and-distance-checks) require finite, positive masses and pivot distances. They do not validate gravity or damping. The model assumes nonnegative linear damping. The paper discusses other friction laws separately. The [console recorders](plots.md#console-sampling-options) require a finite, positive timestep. The library leaves timestep choice to the caller.

## State storage checks

The [state tests](../src/CartPolePhysics.Tests/StateTests.cs) check the property mappings in both precisions. They write distinct values into an offset slice, including angles beyond a full turn, check the whole backing array, edit the array or span and read the properties again after an update.

Colin accepted the exact length requirement on 30 December 2026. In Release at `d1492e3`, all 12 variants accepted short and oversized arrays at construction. Short arrays failed on update. Euler ignored extra elements, while Heun and RK4 failed when [forming a trial state](../src/CartPolePhysics/ElementwiseMath.cs). At `a3ac891` oversized arrays still gave different behaviour and a direct call to `CalcAccelerations` ignored trailing elements. Exact slices now work consistently across methods. See the [argument tests](../src/CartPolePhysics.Tests/StateTests.cs) and [slice updates](physics.md#what-the-tests-establish).

These local Windows x64 Release checks compare `509d2d3` with `a3ac891` (see [earlier commit references](map.md#earlier-commit-references)) using SDK 11.0.101 and the same `net10.0` build on .NET 10.0.16 and 11.0.1. For the second runtime, run the test executable with `dotnet exec --fx-version 11.0.1` and verify `Environment.Version` in the process.

For the [7 December 2026 paper, §5 equations (48)–(51) and §6.3 methods](map.md#paper-and-review-records), use the [default parameters](physics.md#equations-of-motion), zero force, the first pole horizontal to the right and the second down if present. Release from rest at the origin. Compare a slice starting at index two with a separate array. For both pole counts, both precisions and all three methods, every state value matched bit for bit within each runtime at release and after each 0.001 s step through 15 s. The two entries on either side stayed unchanged. Both [console reports](experiments.md) matched the original .NET 10 output on both runtimes.

**Custom memory.** A disposable `MemoryManager<T>` supplied an offset slice without exposing its array. All 18 state-taking constructors worked in each precision on both runtimes. They never requested the span during construction. Each update requested it once. The [alternating-force check](physics.md#sharing-the-derivative-calculation) also matched `a3ac891` bit for bit after every step, with the entries on either side untouched.

**Allocation.** With a preallocated state, `GC.GetAllocatedBytesForCurrentThread()` over 5,000 constructions per case showed 8 extra bytes per instance, or 16 for `float` RK4, compared with the array version. The warmed update loops allocated no managed memory. A separate array-only trial at `a3ac891` found no allocation increase from constructor validation alone. With tiering off, a length check in `CalcAccelerations` replaced three or five individual bounds checks.

### What changed in the generated x64

Both equations classes use `MethodImplOptions.AggressiveInlining` on `CalcAccelerations`. In the runs above, **all 12 cases took less time per step with the hint** on both runtimes, including with the case order reversed. RK4 duplicates more code because each step evaluates four stages. Keeping exception construction in a [separate method](../src/CartPolePhysics/StateValidation.cs) lets the JIT share the failure path.

These local medians for `double` come from a comparison program with a separate namespace per variant. The times measure the update loop in the forward case order. The sizes are for the optimised Tier 1 `Update` method alone. Both columns for each measurement use `Memory<double>` with identical validation.

| Runtime | Method | ns/step without hint | ns/step with hint | Bytes without hint | Bytes with hint |
| --- | --- | ---: | ---: | ---: | ---: |
| 10.0.16 | One-pole Euler | 22.35 | 18.39 | 372 | 574 |
| 10.0.16 | Two-pole RK4 | 179.40 | 152.64 | 2,644 | 4,172 |
| 11.0.1 | One-pole Euler | 22.34 | 18.27 | 372 | 559 |
| 11.0.1 | Two-pole RK4 | 179.32 | 151.77 | 2,570 | 4,063 |

Inspecting the built library separately confirmed that all 12 optimised `Update` methods inlined the length check and acceleration calculation on both runtimes. Code sizes varied slightly. Two-pole `double` RK4 took 4,203 bytes on .NET 10 and 4,089 on .NET 11 in that run.

Use the [inputs above](#state-storage-checks) and default tiering. In each case reset the same array before each run and time 15,000 `Update(0)` calls. Warm up for 450 ms per case and rotate the order over 48 rounds. Include `a3ac891` and a version with the hint and exception construction inside the length check as controls. The original one-pole `double` Euler median was 18.29 ns on both runtimes. In a separate loop adding `physics.State[2]` to a running sum after every step, the new Euler version cost about 0.8 ns more per step than the original. [PaperAnalysis](../src/CartPoleConsole/PaperAnalysis.cs) keeps a live view across each such loop.

Inspect the calling loop as well as the methods in a separate run with `DOTNET_JitDisasm="Run* Update CalcAccelerations"`. The array path through `Memory<T>.Span` checks the backing type and slice bounds and skips `MemoryManager<T>.GetSpan()`. In one-pole Euler without the hint, the JIT passed output addresses on the stack to `CalcAccelerations`. Inlining kept the accelerations in registers for the velocity updates. Both paths used one `SinCos` call and four scalar fused multiply-adds per step. Timings and code size depend on the caller, JIT and hardware.

An earlier trial at `a3ac891` isolated the storage cost by applying the same validation to arrays and memory. For one-pole `double` Euler, memory took 4.2–4.6 ns longer per step with the default inlining decisions. That gap shrank to 0.4–0.5 ns when both versions inlined the calculation and about 0.9 ns when both called it separately. These ranges cover both runtimes and two case orders, with 700 ms of warm-up and 48 timed pairs per case.

## Cost of named access

The JIT inlined the named getters and setters in the measured callers. As with separate `physics.State[i]` expressions, each access still obtained a fresh span. A counting `MemoryManager<double>` confirmed four `GetSpan()` calls for four named reads or four named writes, one for four reads through a local span and one for a two-pole Heun update.

These are local Windows x64 Release measurements on 30 December 2026, comparing the writable properties at `d725f79` with `c204287` on an AMD Ryzen 7 PRO 5750GE. The [runtime versions and state inputs](#state-storage-checks) are the same as above. For all 12 combinations, initialise an offset slice through the properties and compare both the slice and the named values with the original array at release and every step end. All matched bit for bit on both runtimes. The neighbouring values stayed intact.

**Integrator code.** In a separate disassembly run, load both libraries under distinct namespaces and use `DOTNET_JitDisasm="Update Run*"`. With `DOTNET_TieredCompilation=0`, all 12 optimised `Update` listings matched per runtime after normalising namespaces and addresses. With default tiering some Tier 1 Runge–Kutta listings differed in branch layout, registers and stack usage. A control with the same implementation on both sides showed similar differences.

**Time per update.** Pin the measuring thread to one logical processor. Reset the array outside each timed loop of 15,000 calls to `Update(0)`. Warm each case for 600 ms and rotate the order for 64 rounds. Repeat in a fresh process with cases and variants reversed. With default tiering, 46 of the 48 before/after median pairs differed by less than 1%. The largest difference, 6.9% slower for one-pole `float` Heun on .NET 11, disappeared in the reverse run and two repeats. No consistent slowdown emerged. The warmed loops allocated no managed memory.

**Single reads and writes.** In separate loops, sum the first pole angle after each step or assign `CartPosition = i & 1` before each step, starting at `i = 0`. Against fetching `State` and indexing it each time, the absolute differences between median times were below 0.25 ns/step for reads and 0.37 ns/step for writes in all 48 cases. The optimised read loops matched. The two-pole write loops differed in stack usage despite inlining.

**Repeated access.** These ranges span the forward and reverse runs on .NET 10.0.16 and 11.0.1 with default tiering. Each row compares medians in nanoseconds per operation on array-backed storage.

| Operation | One local span | Repeated `State[i]` | Named properties |
| --- | ---: | ---: | ---: |
| Read and sum four `double` values | 2.42–2.57 | 4.68–4.84 | 4.68–4.84 |
| Write four `double` values | 2.68–3.12 | 4.90–5.01 | 4.92–5.23 |
| [Table 5](experiments.md#table-5) Euler update and peak error calculation | 28.34–28.63 | 29.77–29.94 | 29.82–29.96 |

For the first two rows, call a non-inlined helper on a two-pole model 100,000 times per round, using slots 0, 1, 2 and 4. Sum the read results or write the loop counter and the next three integers. Warm up for 450 ms and rotate the variants for 84 rounds. The four named operations and four separate index expressions produced matching optimised instructions. On .NET 10 the four-read helper took 518 bytes in either form and 170 bytes with a local span.

For the last row, vary only the angle read in [`MeasurePeakAngleError`](../src/CartPoleConsole/PaperAnalysis.cs). Warm each version with 600 Euler runs of 15,000 steps. Then rotate the variants for 36 rounds at 1,203,384 steps over 15 s, using the same 1 ms RK4 reference and checking every step end. The named and indexed versions produced the same Tier 1 instructions. Holding the span saved 1.2–1.5 ns per step in paired comparisons. Timing the whole search in one process gave opposing results when the run order changed.

The analysis keeps live spans in the loops and uses `PoleAngle` for setup and the final read in `SimulateDouble`. With this combination, the optimised `RunTable5` and `MeasurePeakAngleError` listings matched `c204287` on both runtimes. For each [console command](experiments.md), alternate the two Release builds in fresh processes with `dotnet exec --fx-version`. After one warm-up pair, the median times over six pairs were within 0.4% including startup. The complete outputs matched.

The [graph sampler](plots.md#winforms-graph) uses named properties so readers can identify both poles during setup and sampling. Compared with direct array access, the median cost rose from about 79 to 84 ns per sample, adding roughly 7–8 µs for all 1,501 samples. After 800 ms of warm-up, time 70 alternating rounds of ten enumerations each, summing all four values. All samples matched exactly. Drawing the graph is outside the measurement.
