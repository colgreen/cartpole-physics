# Build and verification

Run the [repository checks](../AGENTS.md#checks-from-the-repository-root) from the root on Windows. The [C# reviews](code-review.md#review-status) on 30 December 2026 used Windows x64, SDK 11.0.101 and .NET 10.0.16 unless stated otherwise.

## Windows builds and tests

At `98794c2` (same source, tests and figures as `0ca4da5`), Debug and Release built without warnings under the repository settings. All 117 tests passed in each configuration.

- [CartPolePhysics.Tests](../src/CartPolePhysics.Tests/CartPolePhysics.Tests.csproj) runs 111 tests. It compiles the [graph sampler](../src/CartPoleWinForms/GraphSimulation.cs) directly so it can run without Windows Forms.
- [CartPoleWinForms.Tests](../src/CartPoleWinForms.Tests/CartPoleWinForms.Tests.csproj) runs six [offscreen tests](plots.md#winforms-graph) on Windows.

The seven [hinge damping](code-review.md#two-pole-damping-tests) and [precision report](experiments.md#precision-report-tests) cases at `0ca4da5` also passed in separate Release runs with `DOTNET_EnableHWIntrinsic=0`, `DOTNET_TieredCompilation=0` and, on .NET 11.0.1, `DOTNET_ROLL_FORWARD=LatestMajor`.

## Console and figures

The Release console reproduced [§6.2, Table 5](experiments.md#table-5) of the 7 December 2026 paper, including all three adjacent failures. The [endpoint search](experiments.md#why-the-older-search-differs) and [§6.4 precision comparison](experiments.md#precision-comparison) matched the recorded results. The [figure comparison](plots.md#compare-with-the-tracked-files) matched all six CSVs after line ending normalisation and both PNGs byte for byte.

## Project settings

Only [CartPolePhysics](../src/CartPolePhysics/CartPolePhysics.csproj) produces a NuGet package. [CartPoleConsole](../src/CartPoleConsole/CartPoleConsole.csproj), [CartPoleWinForms](../src/CartPoleWinForms/CartPoleWinForms.csproj) and both test projects set `IsPackable` and `GenerateDocumentationFile` to `false`.

### XML documentation

The library generates `CartPolePhysics.xml` alongside its DLL for IntelliSense. An unclosed tag can cause the compiler to omit a method’s entire description. Check the API comments with warnings treated as errors.

```sh
dotnet build src/CartPolePhysics -c Release -warnaserror
```

### Nullable reference types

All five [solution](../src/CartPolePhysics.slnx) projects set `<Nullable>enable</Nullable>` in Debug and Release. Callers can still pass null at runtime. The [argument tests](../src/CartPolePhysics.Tests/StateTests.cs) cover null equations and null arrays converted to [empty state memory](terminology.md#live-state-and-snapshots).

### NuGet package

The [core library](../src/CartPolePhysics/CartPolePhysics.csproj) packs as `Redzen.CartPolePhysics`. Its [MIT notice](../src/CartPolePhysics/LICENSE.txt) is separate from [Lode Working’s licence](../lode-working.LICENSE). See the [release plan](plans/nuget-package.md) for publication status.

Use **Colin Green** for package metadata, copyright notices and new documentation. Preserve the original bylines of published works.

Pack from a clean commit into a fresh output directory. The release command embeds debugging symbols in the DLL, normalises local source paths for Source Link and runs SDK package validation.

```sh
dotnet pack src/CartPolePhysics -c Release -o artifacts/nuget -p:ContinuousIntegrationBuild=true -p:DebugType=embedded -p:EnablePackageValidation=true -warnaserror
```

**1.0.0 local checks, 30 December 2026.** On Windows x64 with SDK 11.0.101 and .NET 10.0.16 the Release solution built without warnings. The following checks passed.

1. Inspect the manifest for ID, version, author, MIT expression and Git commit. Check for one `net10.0` DLL, its XML documentation, the MIT notice, the package README and no package dependencies.
2. Restore the exact version from the local feed alone into an empty cache. Run the [packaged example](../src/CartPolePhysics/README.md#release-a-pole-from-rest) in a new .NET 10 console project.
3. Copy both apps and test projects under `tmp/` without the library source. Replace the three direct library references with `<PackageReference Include="Redzen.CartPolePhysics" Version="[1.0.0]" />`. Check that all four outputs contain the packaged DLL byte for byte.
4. Run [both test suites](#windows-builds-and-tests) and [both console reports](experiments.md) with project and package references. All 117 tests passed in each case. The reports matched line for line, including all three adjacent failures in [Table 5](experiments.md#table-5).

### Build diagnostics

The optional `latest-recommended` analyzers flagged protected fields, parameter names from the paper, deliberate array copies in [StateTests](../src/CartPolePhysics.Tests/StateTests.cs) and test fixture disposal. Renaming public parameters would break named arguments.

When `VSTEST_ARTIFACTS_DIRECTORY` is missing, passing tests can report a fallback to a private temporary directory. Under SDK 11.0.101, upgrading `Microsoft.NET.Test.Sdk` from 18.0.1 to 18.13.0 alone left the notice in place.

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
