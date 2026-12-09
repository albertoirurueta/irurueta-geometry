# Implementation Plan

## Task summary

`Accuracy` (base of `Accuracy2D`/`Accuracy3D`) converts a confidence into a standard-deviation factor, and back, with the
**one-dimensional** normal distribution (`2Φ(k) − 1`), whatever the number of dimensions. The ellipse/ellipsoid
produced by `toEllipse()`/`toEllipsoid()` therefore holds less probability than `getConfidence()` reports (e.g.
`setConfidence(0.95)` gives 85.3% in 2D and 72.1% in 3D). The probability inside `xᵀ Σ⁻¹ x ≤ k²` of an `n`-dimensional
zero-mean Gaussian is `F_χ²(k²; n)`. Fix: use `ChiSqDist` (irurueta-statistics 1.4.1, already a dependency) with
`n = getNumberOfDimensions()`:

- `confidence = ChiSqDist.cdf(k * k, n)`
- `k = sqrt(ChiSqDist.invcdf(confidence, n))`

Source: GitHub issue #88
Base branch: develop

Choices made on the user's behalf (challenge them during review):
- **Default stays a factor.** `DEFAULT_STANDARD_DEVIATION_FACTOR = 2.0` is kept (so the default ellipse/ellipsoid is
  unchanged and the public/protected API is preserved); the default confidence is derived from it per dimension
  (≈ 86.5% in 2D, ≈ 73.9% in 3D) instead of 95.44%. Making the default a 95% confidence would silently enlarge every
  default figure, a larger behaviour change than the issue requires.
- **Per-dimension default via constructors.** The field initialiser of `confidence` cannot know the subclass, so the
  initialiser is removed and every `Accuracy` constructor sets it from `getNumberOfDimensions()` (a constant-returning
  method, already called from constructors by `setCovarianceMatrix`).
- **No new per-axis option.** Nothing in this repository depends on the per-axis meaning (only `Accuracy2D`/`3D` and
  their tests use the conversion), so no extra API is added; the Javadoc states the new meaning explicitly.
- **`flattenTo2D()` keeps passing the same confidence.** The 2D accuracy is then the marginal distribution at that
  confidence (its factor, from `χ²₂`, is smaller than the 3D one, which is the correct marginal behaviour); the
  Javadoc is updated to say so.
- `ChiSqDist` throws the checked `MaxIterationsExceededException` (numerically unstable input only); it is wrapped in
  an `IllegalArgumentException` with the cause, so public signatures do not change.
- Release note: behaviour change (larger figures for the same confidence), documented in `CHANGELOG.md` under
  `[Unreleased]` → `Changed`/`Fixed`. Version choice is left to the release process.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Compute the conversion with the chi-square distribution and `getNumberOfDimensions()`" (`confidence = ChiSqDist.cdf(k * k, n)`, `k = sqrt(ChiSqDist.invcdf(confidence, n))`) | Task 1, Task 2 |
| 2 | "The base class sets `confidence` in a field initialiser, before the subclass is known, so the default needs to be computed per dimension" | Task 1.2 |
| 3 | "Update the Javadoc of `DEFAULT_STANDARD_DEVIATION_FACTOR`, `getStandardDeviationFactor`, `setStandardDeviationFactor`, `getConfidence` and `setConfidence`" | Task 1.4 |
| 4 | "`Accuracy3D.flattenTo2D()` … Check that the result is still what callers expect" | Task 1.5, Task 3.3 |
| 5 | "`Accuracy2DTest` and `Accuracy3DTest` … need to assert `ChiSqDist.cdf(k², n)` instead" | Task 2, Task 3 |
| 6 | "Add a Monte Carlo test: draw samples from `N(0, Σ)` and check that the share falling inside `toEllipse()` / `toEllipsoid()` matches `getConfidence()` within its sampling error" | Task 2.4, Task 3.4 |
| 7 | "Release it in a minor or major version and note it in the changelog" | Task 4 |
| 8 | derived: public/protected API (class names, constructors, public/protected members) is unchanged | Task 1 |

## Current code state

- `src/main/java/com/irurueta/geometry/Accuracy.java` (abstract, `Serializable`):
  - `private static final double DEFAULT_STANDARD_DEVIATION_FACTOR = 2.0`.
  - `protected double standardDeviationFactor = DEFAULT_STANDARD_DEVIATION_FACTOR;`
  - `protected double confidence = 2.0 * NormalDist.cdf(DEFAULT_STANDARD_DEVIATION_FACTOR, 0.0, 1.0) - 1.0;`
  - Four protected constructors (no-arg, `Matrix`, `double confidence`, `Matrix + double`).
  - `setStandardDeviationFactor(k)` recomputes `confidence` with `NormalDist`; `setConfidence(c)` (IAE outside [0, 1])
    recomputes the factor with `NormalDist.invcdf((c + 1) / 2, 0, 1)`.
  - `getSmallest/Largest/AverageAccuracy()` multiply the semi-axes by `standardDeviationFactor`.
  - `abstract int getNumberOfDimensions()` (2 in `Accuracy2D`, 3 in `Accuracy3D`).
- `Accuracy2D.toEllipse()` / `Accuracy3D.toEllipsoid()` scale semi-axes by `standardDeviationFactor`.
  `Accuracy3D.flattenTo2D()` builds `new Accuracy2D(u, confidence)` (3D confidence reused).
- Tests: `src/test/java/com/irurueta/geometry/Accuracy2DTest.java`, `Accuracy3DTest.java` assert the 1D mapping
  (`assertEquals(0.9544, …, 1e-2)`, `2.0 * NormalDist.cdf(k, 0, 1) - 1.0`, `NormalDist.invcdf((conf + 1) / 2, …)`) in
  `constructor_*`, `setStandardDeviationFactor_*`, `setConfidence_*` and the 3D `flattenTo2D_*` test. Tests use
  `UniformRandomizer`; JUnit 5; conventions per `CLAUDE.md` (method names `method_whenCondition_expectedResult`,
  package-private `@Test`, `final var`, no `volatile`, members ordered by visibility).
- `ChiSqDist.cdf(x2, nu)` / `ChiSqDist.invcdf(p, nu)` (static) throw checked `MaxIterationsExceededException`;
  `invcdf` throws IAE outside [0, 1]. Behaviour at p = 0 and p = 1 must be checked against the current
  `NormalDist` behaviour (see Task 1.3).
- Project type: java-library, Maven, Java 21. No Antora pages cover `Accuracy` (`docs/` only has `node_modules`).

## Implementation steps

### Group 1 — Core fix (Parallelizable: yes, single task)

- [x] Task 1. Use the chi-square distribution in `Accuracy` _(java)_ — `Accuracy.java` (ChiSqDist helpers, per-dimension default confidence set in the four constructors, edge confidences 0/1 handled explicitly as factor 0.0/+inf, Javadoc rewritten) and `Accuracy3D.flattenTo2D()` Javadoc; `mvn verify -DskipTests` (Checkstyle/PMD/CPD/SpotBugs) clean. Existing Accuracy2D/3D tests fail on old 1D assertions as expected until Tasks 2-3.
  - [x] Task 1.1. In `Accuracy.java` replace the `NormalDist` import with `com.irurueta.statistics.ChiSqDist` (and
    `MaxIterationsExceededException`); add private helpers
    `private double confidenceFromFactor(double factor)` (`ChiSqDist.cdf(factor * factor, getNumberOfDimensions())`)
    and `private double factorFromConfidence(double confidence)`
    (`Math.sqrt(ChiSqDist.invcdf(confidence, getNumberOfDimensions()))`), each wrapping
    `MaxIterationsExceededException` into `IllegalArgumentException(e)`. Helpers are `private`, so they go in the
    private method band (after public/protected methods).
  - [x] Task 1.2. Remove the initialiser of the `confidence` field; set
    `confidence = confidenceFromFactor(DEFAULT_STANDARD_DEVIATION_FACTOR)` as the first statement of each of the four
    constructors (so `Accuracy2D()` ≈ 0.8647 and `Accuracy3D()` ≈ 0.7385). Constructors taking a confidence keep
    calling `setConfidence`.
  - [x] Task 1.3. `setStandardDeviationFactor` uses `confidenceFromFactor`; `setConfidence` uses
    `factorFromConfidence`. Verify the edge values `confidence = 0.0` and `1.0` (the old code accepted them: factor 0 /
    +∞ with `NormalDist`); keep accepting [0, 1] and keep an equivalent, documented result (factor `0.0` and
    `Double.POSITIVE_INFINITY`) if `ChiSqDist.invcdf` does not already return those; a test pins the behaviour.
  - [x] Task 1.4. Rewrite the Javadoc of `DEFAULT_STANDARD_DEVIATION_FACTOR`, the `standardDeviationFactor` and
    `confidence` fields, `getStandardDeviationFactor`, `setStandardDeviationFactor`, `getConfidence`, `setConfidence`
    and the class: the confidence is the probability that the true value lies inside the ellipse/ellipsoid obtained
    by scaling the semi-axes by the factor, `F_χ²(k²; n)`; a factor of 2.0 is 86.47% in 2D and 73.85% in 3D (not
    95.44%, which only holds per axis in 1D); state that a factor `k` for 95% is ≈ 2.448 in 2D and ≈ 2.795 in 3D.
    Also document in the class Javadoc that setters throw IAE for numerically unstable input.
  - [x] Task 1.5. In `Accuracy3D.flattenTo2D()` update the Javadoc only (code unchanged): the returned `Accuracy2D`
    has the same confidence, hence a smaller factor than this instance (marginal distribution of x/y).
  - [x] Task 1.6. Delegate compilation check (`mvn -q compile -Dquality.skip=true`) to `iru-gate-runner`.

### Group 2 — Tests (Parallelizable: yes — `Accuracy2DTest` and `Accuracy3DTest` are different files)

- [x] Task 2. Update `Accuracy2DTest` for the 2D chi-square mapping _(java)_ — `Accuracy2DTest` (9 tests pass, Monte Carlo + closed-form + edge tests added; coverage see Group 2 note; Checkstyle/PMD/CPD/SpotBugs clean)
  - [x] Task 2.1. Replace the `NormalDist` import with `ChiSqDist`; in `constructor_*` assert
    `ChiSqDist.cdf(4.0, 2)` (≈ 0.8647) as default confidence instead of 0.9544 / the 1D formula.
  - [x] Task 2.2. `setStandardDeviationFactor_whenValid_…` asserts `ChiSqDist.cdf(factor * factor, 2)`;
    `setConfidence_whenValid_…` asserts `Math.sqrt(ChiSqDist.invcdf(conf, 2))` and the round trip.
  - [x] Task 2.3. Add a closed-form check: for `n = 2`, `setConfidence(0.95)` gives `k = sqrt(-2 ln 0.05)` (≈ 2.448),
    and confidence 0.0/1.0 edge behaviour from Task 1.3.
  - [x] Task 2.4. Add `toEllipse_whenSamplingGaussian_shareInsideMatchesConfidence`: with a fixed-seed
    `java.util.Random` (deterministic; `UniformRandomizer` is not seedable), build a random SPD 2×2 covariance, set a
    confidence (e.g. 0.95), draw N ≈ 100 000 samples from `N(0, Σ)` (Cholesky/`U·diag(√s)` of the covariance via
    `Matrix`), count those with `ellipse.isLocus` / the Mahalanobis test against `toEllipse()`, and assert the share
    equals `getConfidence()` within ~4 standard errors `√(p(1 − p)/N)`.
  - [x] Task 2.5. Delegate `mvn test -Dtest=Accuracy2DTest -Dquality.skip=true` to `iru-gate-runner`.
- [x] Task 3. Update `Accuracy3DTest` for the 3D chi-square mapping _(java)_ — `Accuracy3DTest` (14 tests pass; added closed-form, edge, Monte Carlo ellipsoid and flattenTo2D (no z-correlation) tests; existing flatten test updated to compare with the 2D factor ratio; quality gates clean). Note: `flattenTo2D()` flattens the plane section (conditional covariance), which equals the xy marginal only when x/y are uncorrelated with z; the share test therefore uses a block-diagonal covariance.
  - [x] Task 3.1. Same replacements as Task 2.1–2.2 with `n = 3` (default confidence `ChiSqDist.cdf(4.0, 3)` ≈ 0.7385).
  - [x] Task 3.2. Add closed-form check: for `n = 3`, `setConfidence(0.95)` gives `k` ≈ 2.795 (root of
    `erf(k/√2) − √(2/π) k e^{−k²/2} = 0.95`, assert within 1e-3) and the 0.0/1.0 edge behaviour.
  - [x] Task 3.3. Update `flattenTo2D_whenValid_returnsExpectedAccuracy2D`: the result keeps the confidence, its factor
    equals `sqrt(ChiSqDist.invcdf(confidence, 2))` (smaller than the 3D factor), and the share of 3D samples
    projected to x/y falling inside the flattened ellipse matches the confidence.
  - [x] Task 3.4. Add `toEllipsoid_whenSamplingGaussian_shareInsideMatchesConfidence` (same method as Task 2.4 with a
    3×3 covariance and `toEllipsoid()`).
  - [x] Task 3.5. Delegate `mvn test -Dtest=Accuracy3DTest -Dquality.skip=true` to `iru-gate-runner`.

### Group 3 — Changelog and full validation (Parallelizable: yes, single task; depends on Groups 1–2)

- [x] Task 4. Changelog and quality gates _(untagged)_ — CHANGELOG.md updated; full `mvn clean install` BUILD SUCCESS (6440 tests, 0 failures, 0 Checkstyle violations; PMD/CPD/SpotBugs clean); build-info.properties reverted; no dependency limitations found.
  - [x] Task 4.1. Add to `CHANGELOG.md` `[Unreleased]` → `### Fixed`: "`Accuracy`/`Accuracy2D`/`Accuracy3D` now convert
    between confidence and standard-deviation factor with the chi-square distribution of the number of dimensions, so
    the ellipse/ellipsoid holds the reported probability (#88). **Behaviour change**: for the same confidence,
    ellipses and ellipsoids are larger; the default (factor 2.0) now reports 86.47% (2D) / 73.85% (3D)." Mention the
    downstream users (irurueta-navigation, irurueta-navigation-indoor) and that it should ship in a minor/major
    release.
  - [x] Task 4.2. Run the full `mvn clean install` via `iru-gate-runner` (tests, Checkstyle, PMD, CPD, SpotBugs); then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 4.3. Report to the user dependency limitations, if any: none expected (`ChiSqDist` already provides cdf and
    invcdf); mention if `ChiSqDist.invcdf` misbehaves at p = 0/1 so an issue can be filed in irurueta-statistics.
