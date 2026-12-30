# Build and verification

Run the [repository checks](../AGENTS.md#checks-from-the-repository-root) from the root on Windows. The [C# reviews](code-review.md#review-status) on 30 December 2026 used Windows x64, SDK 11.0.101 and .NET 10.0.16 unless stated otherwise.

## Windows builds and tests

All tests passed in both Debug and Release at each revision. Counts are per configuration. [CartPolePhysics.Tests](../src/CartPolePhysics.Tests/CartPolePhysics.Tests.csproj) compiles the [graph sampler](../src/CartPoleWinForms/GraphSimulation.cs) directly, so it can run without Windows Forms. [CartPoleWinForms.Tests](../src/CartPoleWinForms.Tests/CartPoleWinForms.Tests.csproj) exercises the [form offscreen](plots.md#winforms-graph) on Windows.

| Revision | Change | Physics, console and sampler | WinForms | Total |
| --- | --- | ---: | ---: | ---: |
| `26c62d3` | Start of the first review | 64 | 5 | 69 |
| `91ab1c4` | Start of the second review | 104 | 5 | 109 |
| `3ad1666` | [Rectangle zoom and undo](plots.md#rectangle-zoom) | 104 | 6 | 110 |
| `0ca4da5`, `98794c2` | [Hinge damping](code-review.md#two-pole-damping-tests) and [precision report](experiments.md#precision-report-tests) | 111 | 6 | 117 |

From `91ab1c4` through `98794c2`, both configurations built without warnings under the repository settings. The last two revisions have identical source, tests and figure files.

The seven new Release cases at `0ca4da5` also passed with `DOTNET_EnableHWIntrinsic=0` and `DOTNET_TieredCompilation=0` in separate .NET 10.0.16 runs, and with `DOTNET_ROLL_FORWARD=LatestMajor` on .NET 11.0.1. Each precision test compares simulations within one process.

## Console and figures

The Release console at `26c62d3`, `91ab1c4`, `0ca4da5` and `98794c2` reproduced [§6.2, Table 5](experiments.md#table-5) of the 7 December 2026 paper, including all three adjacent failures. The [older endpoint search](experiments.md#why-the-older-search-differs) and [§6.4 precision comparison](experiments.md#precision-comparison) also matched the recorded results. The complete Release output of `--table5` and `--analyse` at `0ca4da5` matched `3ad1666` line for line.

The [figure comparison](plots.md#compare-with-the-tracked-files) used fresh directories. All six CSVs matched the tracked files after normalising line endings and both PNGs matched byte for byte.

## Project settings

Only [CartPolePhysics](../src/CartPolePhysics/CartPolePhysics.csproj) produces a NuGet package. [CartPoleConsole](../src/CartPoleConsole/CartPoleConsole.csproj), [CartPoleWinForms](../src/CartPoleWinForms/CartPoleWinForms.csproj) and both test projects set `IsPackable` and `GenerateDocumentationFile` to `false`.

### XML documentation

The library leaves XML generation off by default. An unclosed tag can cause the compiler to omit a method’s entire description. Check the API comments from the repository root with this build.

```sh
dotnet build src/CartPolePhysics -c Release -p:GenerateDocumentationFile=true -warnaserror
```

Both reviews passed this check. After `46b9ae0`, clean Debug and Release builds generated no project XML files unless requested.

### Nullable reference types

All five [solution](../src/CartPolePhysics.sln) projects set `<Nullable>enable</Nullable>` in Debug and Release. Callers can still pass null at runtime. The [argument tests](../src/CartPolePhysics.Tests/StateTests.cs) cover null equations and null arrays converted to [empty state memory](terminology.md#live-state-and-snapshots).

At [`c204287`](map.md#earlier-commit-references) on 30 December 2026, `dotnet build src/CartPolePhysics.sln -c Release -t:Rebuild -warnaserror` produced no warnings. All 57 physics and sampler tests and 5 WinForms tests passed.

### NuGet package

**Before publishing**, supply the metadata and choose a distinct version for the [breaking API changes](../README.md#cartpolephysics). The default package has version `1.0.0`, description `Package Description` and no readme. No package was published.

At `31d8232`, `dotnet pack src/CartPolePhysics.sln -c Release` produced three packages. The tests already disabled packaging. After `46b9ae0`, only the library package remained in both configurations. At `91ab1c4`, a local consumer restored the Release package in isolation and its DLL matched the Release build byte for byte.

### Build diagnostics

The optional `latest-recommended` analyzers flagged protected fields, the paper’s parameter names and deliberate array copies in [StateTests](../src/CartPolePhysics.Tests/StateTests.cs). Renaming public parameters would break named arguments. At `91ab1c4` the 15 analyzer warnings also included disposal in two test fixtures.

The test runner can report a fallback to a private temporary directory when `VSTEST_ARTIFACTS_DIRECTORY` is missing. Changing only `Microsoft.NET.Test.Sdk` from 18.0.1 to 18.13.0 in both test projects reproduced the notice under SDK 11.0.101. It also appeared in passing runs at `91ab1c4` and `98794c2`.

## Physics checks outside the test suite

### Force and moment balance

For the [two-pole output fix](code-review.md#two-outputs-sharing-a-variable) in `09e176d`, use the [alternating-force inputs](physics.md#alternating-force-check) for [§5 (48)–(51) and §6.3 of the 7 December 2026 paper](map.md#paper-and-review-records). On both .NET 10.0.16 and 11.0.1, states before and after the fix matched bit for bit at release and after every 0.001 s step through 2 s, across both pole counts, both precisions and all three methods. Verify which DLL each run loads. In a first attempt MSBuild selected a saved copy under the comparison project ahead of its `HintPath`.

At the start of each of those 2,000 steps, use the computed accelerations to reconstruct each rod's centre acceleration from (5)–(6), adding cart acceleration horizontally. Calculate the hinge force from mass times acceleration and gravity. Check horizontal force balance for the system and the moment about each rod's centre with inertia `mr²/3`, including damping. Using double arithmetic for these checks, the absolute residuals stayed below 10⁻⁵ N and 10⁻⁵ N m for `float`, and 10⁻¹¹ N and 10⁻¹¹ N m for `double`. These local tolerances test the equations at the sampled states. They do not bound trajectory error.

### Independent dynamics check

For [§5 (48)–(51) and §6.3 of the 7 December 2026 paper](map.md#paper-and-review-records), use the [alternating-force inputs](physics.md#alternating-force-check) with each of the 12 combinations of pole count, precision and integrator. At the start of each 0.001 s step through 2 s, take the library's state and the supplied parameters rounded to the model precision. Solve the coupled equations in double precision by Gaussian elimination, with `a` the cart acceleration and `αᵢ` each pole's angular acceleration.

```text
m_tot a + Σ(mᵢ rᵢ cos θᵢ αᵢ) = f − b_c v + Σ(mᵢ rᵢ ωᵢ² sin θᵢ)
mᵢ rᵢ cos θᵢ a + (mᵢ rᵢ² + mᵢ (2rᵢ)² / 12) αᵢ = mᵢ g rᵢ sin θᵢ − b_pᵢ ωᵢ
```

Check the accelerations, then use this solve at every stage to calculate the expected state one step later. At `91ab1c4` the local checks passed with the project reference on .NET 10.0.16 and the packaged DLL on .NET 10.0.16 and 11.0.1. Absolute tolerances for accelerations (m/s² and rad/s²) were 10⁻⁵ for `float` and 10⁻¹¹ for `double`. For each step-end [state component in its own units](terminology.md#state) they were 10⁻⁶ and 10⁻¹² respectively. Restarting the comparison at each step tests the implementation and gives no bound on accumulated trajectory error.
