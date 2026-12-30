# Redzen.CartPolePhysics 1.0.0

**Awaiting Colin’s review · 30 December 2026.** Colin chose `Redzen.CartPolePhysics` version `1.0.0` and the [MIT licence](../../src/CartPolePhysics/LICENSE.txt) for the core library. He authorised committing and pushing the review branch. Show him the verified package before publishing to NuGet.org.

## Package identity

The Redzen prefix groups independently versioned .NET libraries. The [package](../../src/CartPolePhysics/README.md) has no package dependencies. Only the [package ID](../../src/CartPolePhysics/CartPolePhysics.csproj) uses the prefix. The assembly remains `CartPolePhysics.dll` and [the namespaces](../terminology.md#pole-count-and-precision) stay unchanged.

Colin has published [Redzen](https://www.nuget.org/packages/Redzen/1.0.0.1) since 2015. He deferred [prefix reservation](https://learn.microsoft.com/en-us/nuget/nuget-org/id-prefix-reservation). The [NuGet version index](https://learn.microsoft.com/en-us/nuget/api/package-base-address-resource#enumerate-package-versions) returned HTTP 404 for `redzen.cartpolephysics` on 30 December 2026. This check does not reserve the ID.

## Review and publication

1. Run the [Windows checks](../../AGENTS.md#checks-from-the-repository-root) and [isolated package checks](../verification.md#nuget-package) on the committed source. Keep the tested file at `artifacts/nuget/Redzen.CartPolePhysics.1.0.0.nupkg`. Verify the manifest’s repository commit against the pushed branch and give Colin the package, its SHA-256 and the test results.
2. After Colin approves the artifact, recheck the ID and checksum and [publish](https://learn.microsoft.com/en-us/nuget/nuget-org/publish-a-package) the same file as `colgreen`. Tag the package’s source commit.
3. Once NuGet.org lists the package, restore it from the public feed into a fresh cache and run the example. Add the install command to the [repository README](../../README.md#cartpolephysics). Document any changes to simulation results in future release notes.

The Redzen split is outside this release. Colin will revisit [SharpNEAT](../physics.md#sharpneat-benchmark-compatibility) separately.
