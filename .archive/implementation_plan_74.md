# Implementation Plan

## Task summary

Add support for estimating **2D metric (similarity) transformations from line correspondences** and **3D metric
transformations from plane correspondences**, to match what already exists for affine and projective transformations
(constructors/setters, non-robust estimators, robust estimators, refiners). Today `MetricTransformation2D/3D` can only be
built from points (`setTransformationFromPoints` -> `MetricTransformation2D/3DEstimator`).

Math (from the issue): `x' = s*R*x + t`. A normalized line/plane `(n, d)` maps to `n' = ±R*n`, `d' = ±(s*d - (R*n)·t)`
(sign `±` = homogeneous sign, unknown per correspondence). Minimum correspondences: **3 lines (2D)**, **4 planes (3D)**.
Fewer is always degenerate (two lines / three planes meet in one point, so the scale is unobservable), so the new
estimators have **no weak minimum size**.

Choices made on the user's behalf (challenge them at review):
- **Standalone class families.** The new robust estimators are new abstract classes
  (`LineCorrespondenceMetricTransformation2DRobustEstimator`, `PlaneCorrespondenceMetricTransformation3DRobustEstimator`)
  that do not extend or rename the existing point-based `MetricTransformation2D/3DRobustEstimator` (public API must be
  preserved). They copy the structure of the point-based metric ones (settings, `create(...)` factories,
  `attemptRefine`) and of the affine line/plane ones (line/plane lists, algebraic residual).
- **Algorithm.** Closed form, LMSE for N > minimum, decoupled: rotation first, then a linear least-squares solve for
  `(s, t)`. 2D: rotation from the averaged doubled normal angles `θ = ½·atan2(Σ sin 2Δ, Σ cos 2Δ)` (sign-invariant), then
  `λ_i·d'_i = s·d_i - (R·n_i)·t` solved with `irurueta-algebra`; resolve the π ambiguity by requiring `s > 0`.
  3D: initial rotation from the nearest-similarity projection of the affine plane DLT, orient the output planes with
  `λ_i = sign(n'_i·R0·n_i)`, optimal rotation from `M = Σ n_i n'_iᵀ` (Kabsch, reflection handled as in
  `MetricTransformation3DEstimator`), then the linear solve for `(s, t)`. Rank-deficient system or `s <= 0` throws
  `CoincidentLinesException` / `CoincidentPlanesException`.
- **Inputs are never mutated.** `AffineTransformation2D.setTransformationFromLines` normalizes the caller's lines in
  place; the new code works on normalized copies.
- **Residual** for robust estimators and refiners: the same algebraic residual as the affine line/plane families,
  `1 - |l'·T(l)|` on normalized lines/planes, with the same default thresholds (`DEFAULT_THRESHOLD = 1e-6`).
- **Dependencies.** Reuse `irurueta-algebra` (`Matrix`, `SingularValueDecomposer`, `Utils.solve`/`det`); no algorithm is
  missing from the dependencies, so no issue is needed in `irurueta-algebra`/`irurueta-numerical` (re-check while
  coding; if something has to be written locally, report which dependency should get it).
- Out of scope (issue lists them as follow-ups): Euclidean (scale 1) from lines/planes, metric 3D from `Line3D`,
  geometric (instead of algebraic) residual.
- Test lesson from #70/#71: with `THRESHOLD = 1e-6` the `10 * THRESHOLD` outlier margin is negligible against
  `STD_ERROR = 100`; build robust-estimator test outliers explicitly well away from the data (do not copy the
  point-based tests' outlier generation blindly) and assert with tolerances justified by the conditioning of the data.

Source: GitHub issue #74
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

The issue states no formal acceptance criteria; the criteria below are derived from its title and task list.

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | derived: a 2D metric transformation can be recovered from >= 3 line correspondences (constructor, `setTransformationFromLines`, non-robust estimator), including output lines with flipped sign and rotations near ±π | Task 1, Task 7 |
| 2 | derived: a 3D metric transformation can be recovered from >= 4 plane correspondences (constructor, `setTransformationFromPlanes`, non-robust estimator), including flipped-sign output planes | Task 2, Task 8 |
| 3 | derived: degenerate configurations (parallel/concurrent lines, planes with dependent normals) raise `CoincidentLinesException`/`CoincidentPlanesException`, and caller's lines/planes are not mutated | Task 1, Task 2, Task 7, Task 8 |
| 4 | derived: RANSAC, LMedS, MSAC, PROSAC and PROMedS robust estimators exist for line (2D) and plane (3D) correspondences, discard outliers and optionally refine with the new refiners | Task 3, Task 4, Task 5, Task 6 |
| 5 | derived: public API of existing classes is unchanged (additive only) and `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs) passes with >= 80 % coverage on new classes | Task 9 |
| 6 | derived: Antora docs and `CHANGELOG.md` describe the new capability, and the statement that no line/plane flavor exists for Euclidean/metric is corrected | Task 9 |

## Current code state

- Project: Java 21 library, Maven (no wrapper), single module `irurueta-geometry`; packages `com.irurueta.geometry`,
  `.estimators`, `.refiners`; `irurueta-algebra`, `irurueta-numerical`, `irurueta-statistics`, `irurueta-sorting`
  dependencies. Conventions in `CLAUDE.md` (no `m` prefix, members ordered by visibility, `final var`, test names
  `methodBeingTested_whenCondition_expectedResult` package-private, no `volatile`, "single thread" Javadoc note,
  refinement fallbacks catch `RuntimeException`, `locked` reset in `finally`).
- Point-based metric (models to mirror), `src/main/java/com/irurueta/geometry/estimators/`:
  `MetricTransformation2DEstimator` (+`Listener`; `MINIMUM_SIZE = 3`, `WEAK_MINIMUM_SIZE = 2`; SVD rotation, reflection
  fix, scale and translation), `MetricTransformation3DEstimator` (4 / 3),
  `MetricTransformation2D/3DRobustEstimator` (abstract, `create(...)` factories with `DEFAULT_ROBUST_METHOD = PROMEDS`,
  `attemptRefine` using `MetricTransformation2D/3DRefiner`, inner `RobustListener`), and the 10 concrete
  `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}MetricTransformation{2,3}DRobustEstimator`.
- Line/plane models: `LineCorrespondenceAffineTransformation2DRobustEstimator` (abstract, residual
  `1 - |outputLine.dotProduct(T(inputLine))|`, `RobustListener.computeResidual`), `PlaneCorrespondenceAffineTransformation3DRobustEstimator`,
  and their 5 concrete subclasses each (RANSAC `DEFAULT_THRESHOLD = 1e-6`, `computeAndKeepResiduals`, etc.).
- Refiners, `src/main/java/com/irurueta/geometry/refiners/`: `MetricTransformation2DRefiner` /
  `MetricTransformation3DRefiner` (extend `PairMatchesAndInliersDataRefiner<T, Point, Point>`; 3D params
  `[s, qa, qb, qc, qd, tx, ty, tz]`), `LineCorrespondenceAffineTransformation2DRefiner` /
  `PlaneCorrespondenceAffineTransformation3DRefiner` (line/plane residual, `GradientEstimator`).
- `MetricTransformation2D` / `MetricTransformation3D`: only `setTransformationFromPoints` (overriding the Euclidean one)
  and constructors from points; both delegate to a private `internalSetMetricTransformationFromPoints`.
  `Line2D.dotProduct` and `Plane.dotProduct` normalize both operands in place.
- Exceptions available: `CoincidentLinesException`, `CoincidentPlanesException`.
- Tests: `src/test/java/com/irurueta/geometry/{estimators,refiners}/` one test class per production class
  (e.g. `MetricTransformation2DEstimatorTest`, `RANSACLineCorrespondenceAffineTransformation2DRobustEstimatorTest`,
  `MetricTransformation2DRefinerTest`); `MetricTransformation2DTest`/`3DTest` in `src/test/java/com/irurueta/geometry/`.
- Docs: `docs/modules/ROOT/pages/transformation-estimators.adoc` (states, around lines 125-130, that no line/plane
  flavor exists for Euclidean/metric; "20 concrete robust subclasses"), `transformations.adoc`, `estimators.adoc`,
  `whats-new.adoc`; `CHANGELOG.md` has an `[Unreleased] / Added` section.
- Build artifact reminder: never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

## Implementation steps

### Group 1 — Non-robust estimators and refiners (Parallelizable: yes — four independent new classes with their own tests, no shared files)

- [x] Task 1. 2D line-correspondence metric estimator _(java)_ — tests in LineCorrespondenceMetricTransformation2DEstimatorTest (15 tests; 97.2% line / 90.0% branch coverage), no new Checkstyle/PMD/SpotBugs/CPD issues.
  - [x] Task 1.1. Create `estimators/LineCorrespondenceMetricTransformation2DEstimatorListener.java` (`onEstimateStart`,
    `onEstimateEnd`, same shape as `MetricTransformation2DEstimatorListener`). — done.
  - [x] Task 1.2. Create `estimators/LineCorrespondenceMetricTransformation2DEstimator.java`: `MINIMUM_SIZE = 3`, no weak
    minimum; constructors (empty, lines, listener, listener+lines); `getInputLines/getOutputLines/setLines`
    (`IllegalArgumentException` if sizes differ or `< MINIMUM_SIZE`, `LockedException` when locked), `isReady`,
    `isLocked`, `estimate()` / `estimate(MetricTransformation2D result)` throwing `LockedException`, `NotReadyException`,
    `CoincidentLinesException`; `locked` reset in `finally`; Javadoc notes single-thread use and why 2 lines are not enough.
    Algorithm as in the Task summary, on normalized *copies* of the lines. — done.
  - [x] Task 1.3. Create `LineCorrespondenceMetricTransformation2DEstimatorTest`: random metric transformation (angles
    across (-π, π], including near ±π) -> transform random lines -> recover scale/rotation/translation; output lines with
    random sign flips; over-determined case with small noise (LMSE); parallel lines and concurrent lines ->
    `CoincidentLinesException`; inputs not mutated; listener callbacks; locked/ready; `IllegalArgumentException` cases. — done (15 tests).
- [x] Task 2. 3D plane-correspondence metric estimator _(java)_ — tests in PlaneCorrespondenceMetricTransformation3DEstimatorTest (20 tests; 98.5% line / 95.2% branch coverage), no new Checkstyle/PMD/SpotBugs/CPD issues. Initial rotation from sign enumeration of the two least-parallel normals + Kabsch instead of the affine plane DLT (DLT accepts exactly 4 planes and fails on valid metric sets with parallel planes).
  - [x] Task 2.1. Create `estimators/PlaneCorrespondenceMetricTransformation3DEstimatorListener.java`.
  - [x] Task 2.2. Create `estimators/PlaneCorrespondenceMetricTransformation3DEstimator.java`: `MINIMUM_SIZE = 4`, same
    API shape as Task 1.2 with `Plane`/`MetricTransformation3D`/`CoincidentPlanesException`. If the affine plane DLT
    (`AffineTransformation3D.setTransformationFromPlanes`) must be reused for the initial rotation, call it on copies or
    extract a non-mutating helper without changing the public API.
  - [x] Task 2.3. Create `PlaneCorrespondenceMetricTransformation3DEstimatorTest` with the same scenarios as Task 1.3
    (random rotations, flipped-sign output planes, noisy LMSE, coplanar/parallel-normal degenerate sets, unmodified inputs).
- [x] Task 3. 2D line-correspondence metric refiner _(java)_ — tests in LineCorrespondenceMetricTransformation2DRefinerTest (11 tests; 100% line / 90.9% branch coverage), no new Checkstyle/PMD/SpotBugs/CPD issues (CPD duplication with sibling refiners' constructor/setter/evaluator boilerplate added to `cpd-exclusions.txt`).
  - [x] Task 3.1. Create `refiners/LineCorrespondenceMetricTransformation2DRefiner.java` extending
    `PairMatchesAndInliersDataRefiner<MetricTransformation2D, Line2D, Line2D>`: Levenberg-Marquardt over the parameters
    used by `MetricTransformation2DRefiner`, residual `1 - |outputLine·T(inputLine)|` as in
    `LineCorrespondenceAffineTransformation2DRefiner`, covariance when `keepCovariance`, `refine(...)` falls back to the
    input estimation on any `RuntimeException`, `locked` reset in `finally`, `getRefinementStandardDeviation` (default
    constant documented).
  - [x] Task 3.2. Create `LineCorrespondenceMetricTransformation2DRefinerTest`: refinement of a perturbed estimate lowers
    the total residual; covariance kept / not kept; failure fallback; locked/ready behavior (follow
    `MetricTransformation2DRefinerTest` and `LineCorrespondenceAffineTransformation2DRefinerTest`).
- [x] Task 4. 3D plane-correspondence metric refiner _(java)_ — tests in PlaneCorrespondenceMetricTransformation3DRefinerTest (17 tests; 100% line / 86.4% branch coverage), no new Checkstyle/PMD/SpotBugs/CPD issues (CPD duplication with sibling refiners' boilerplate added to `cpd-exclusions.txt`).
  - [x] Task 4.1. Create `refiners/PlaneCorrespondenceMetricTransformation3DRefiner.java` (params `[s, quaternion, t]` as
    `MetricTransformation3DRefiner`, plane residual as `PlaneCorrespondenceAffineTransformation3DRefiner`; same
    fallback/locking rules as Task 3.1).
  - [x] Task 4.2. Create `PlaneCorrespondenceMetricTransformation3DRefinerTest` (same scenarios as Task 3.2). — `src/test/java/com/irurueta/geometry/refiners/PlaneCorrespondenceMetricTransformation3DRefinerTest.java` added.
  - [x] Task 4.3. Validate Group 1: delegate to `iru-gate-runner` (`iru-java-test` with the four new test classes) rather
    than running Maven in the main conversation. — `mvn clean install` green: 4268 tests, Checkstyle/PMD/CPD/SpotBugs 0.

### Group 2 — Robust estimators and transformation-class API (Parallelizable: yes — new robust classes and edits to `MetricTransformation2D`/`3D` touch disjoint files; they only consume the Group 1 estimators/refiners)

- [x] Task 5. 2D line-correspondence metric robust estimators _(java)_ — 6 new production classes + 6 test classes (195 tests); coverage 89.7–100% line / 90–100% branch (abstract base 100%/96.4%); no new Checkstyle/PMD/CPD/SpotBugs issues (CPD groups mirroring affine/metric families added to `cpd-exclusions.txt`).
  - [x] Task 5.1. Create `estimators/LineCorrespondenceMetricTransformation2DRobustEstimatorListener.java` and the
    abstract `LineCorrespondenceMetricTransformation2DRobustEstimator.java` (settings `confidence`, `maxIterations`,
    `progressDelta`, `refineResult`, `keepCovariance`, inliers data, quality scores; `create(...)` factory overloads with
    `DEFAULT_ROBUST_METHOD = PROMEDS`; `attemptRefine` using `LineCorrespondenceMetricTransformation2DRefiner`;
    `RobustListener` computing the algebraic residual; `getMinimumPoints`/sample size 3 via
    `LineCorrespondenceMetricTransformation2DEstimator.MINIMUM_SIZE`, no weak minimum parameter).
  - [x] Task 5.2. Create `RANSAC`, `LMedS`, `MSAC`, `PROSAC`, `PROMedS` `LineCorrespondenceMetricTransformation2DRobustEstimator`
    (threshold / stop-threshold constants and `computeAndKeepResiduals` copied from the matching
    `…LineCorrespondenceAffineTransformation2DRobustEstimator` classes).
  - [x] Task 5.3. Create one test class per concrete class plus `LineCorrespondenceMetricTransformation2DRobustEstimatorTest`
    for the `create` factories: all constructors/getters/setters, estimation with ~20 % outliers, inliers/residuals data,
    refinement with and without covariance, quality-score variants. Generate outliers explicitly far above the
    threshold (see Task summary); keep tests deterministic enough to avoid the flakiness fixed in #70/#71.
- [x] Task 6. 3D plane-correspondence metric robust estimators _(java)_ — 6 new production classes + 6 test classes (126 tests); coverage 89.7–98.7% line / 96.4–100% branch; no new Checkstyle/PMD/CPD/SpotBugs issues (CPD groups mirroring affine/metric families added to `cpd-exclusions.txt`).
  - [x] Task 6.1. Create `PlaneCorrespondenceMetricTransformation3DRobustEstimatorListener.java` and the abstract
    `PlaneCorrespondenceMetricTransformation3DRobustEstimator.java` (same design as Task 5.1, sample size 4, refiner from
    Task 4). — both files added in `estimators/`.
  - [x] Task 6.2. Create the five concrete `RANSAC/LMedS/MSAC/PROSAC/PROMedS…PlaneCorrespondenceMetricTransformation3DRobustEstimator`. — added; CPD groups appended to `cpd-exclusions.txt`.
  - [x] Task 6.3. Create the six test classes (five concrete + factories), same scenarios as Task 5.3. — added in `src/test/java/com/irurueta/geometry/estimators/`.
- [x] Task 7. `MetricTransformation2D` from lines _(java)_ — 5 tests added in MetricTransformation2DTest; MetricTransformation2D 97.1% line / 75% branch; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. In `MetricTransformation2D.java` add the constructor
    `MetricTransformation2D(Line2D, Line2D, Line2D, Line2D, Line2D, Line2D) throws CoincidentLinesException` and
    `setTransformationFromLines(...)` (same arguments) delegating to `LineCorrespondenceMetricTransformation2DEstimator`
    through a private `internalSetMetricTransformationFromLines` (keep members ordered public -> private); Javadoc
    describes minimum size and degenerate configurations. Do not change existing signatures. — implemented in
    `MetricTransformation2D.java`.
  - [x] Task 7.2. Extend `MetricTransformation2DTest`: recovery from 3 lines, constructor vs setter, degenerate ->
    `CoincidentLinesException`, input lines not mutated. — 5 tests added in `MetricTransformation2DTest.java`.
- [x] Task 8. `MetricTransformation3D` from planes _(java)_ — 5 tests added in MetricTransformation3DTest; MetricTransformation3D 97.0% line / 75% branch; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 8.1. In `MetricTransformation3D.java` add the constructor with 4 input + 4 output `Plane`s and
    `setTransformationFromPlanes(...)`, delegating to `PlaneCorrespondenceMetricTransformation3DEstimator`
    (`CoincidentPlanesException`). — implemented in `MetricTransformation3D.java`.
  - [x] Task 8.2. Extend `MetricTransformation3DTest` analogously to Task 7.2. — 5 tests added in `MetricTransformation3DTest.java`.
  - [x] Task 8.3. Validate Group 2: delegate to `iru-gate-runner` (tests of all new/changed classes, then the
    code-quality gate, coverage >= 80 % on new classes). — license headers 30/30 compliant, Javadoc complete (`javadoc:jar` clean), 469 scoped tests pass, all new classes >= 89.7% line coverage, `mvn clean install` green: 4599 tests, Checkstyle/PMD/CPD/SpotBugs 0.

### Group 3 — Documentation and final verification (Parallelizable: yes — single task chain, nothing to conflict with)

- [x] Task 9. Docs, changelog and full build _(untagged — documentation/verification)_ — `mvn clean install` BUILD SUCCESS (4599 tests, 0 failures), Checkstyle/PMD/CPD/SpotBugs 0 issues, overall line coverage 94.5% (new classes 89.7-100%).
  - [x] Task 9.1. Update `docs/modules/ROOT/pages/transformation-estimators.adoc`: remove/adjust the "no line/plane flavor
    for Euclidean/metric" statements, add the two new families (estimators, refiners, 10 robust classes, new total of
    concrete robust subclasses), the minimum-size/degeneracy table and the derivation from the Task summary; update
    `transformations.adoc` (new constructors/setters), `estimators.adoc` (table rows that mention closed-form line/plane
    estimators) and `whats-new.adoc` if it lists changes. Use `/iru-update-docs` to apply and build the Antora site.
  - [x] Task 9.2. `CHANGELOG.md`: add an `### Added` entry under `[Unreleased]` describing metric transformation
    estimation from 2D lines / 3D planes (constructors, setters, estimators, refiners, robust estimators), referencing #74.
  - [x] Task 9.3. Run `mvn clean install` (via `iru-gate-runner`; license-header check via `/iru-check-license` and
    Javadoc audit via `/iru-java-javadoc` for the new classes). Fix Checkstyle/PMD/CPD/SpotBugs findings; add
    `cpd-exclusions.txt` entries only where the duplication intentionally mirrors the existing affine/metric families.
    Revert `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).
  - [x] Task 9.4. Report to the user which dependency features were missing or limited (if any), e.g. an `irurueta-algebra`
    capability that had to be written locally, so they can open an issue in that repository; otherwise state that none were.
  - Notes: 9.1 via `/iru-update-docs` (transformation-estimators, transformations, estimators, whats-new pages; Antora
    build clean). 9.2 `CHANGELOG.md` `[Unreleased] / Added` entry (#74). 9.3 license headers 40/40 compliant, Javadoc audit
    no gaps; all 92 new `cpd-exclusions.txt` lines are still needed (none stale). 9.4 none missing in irurueta-algebra;
    irurueta-numerical: no public concrete `InliersData`, LM fitter cannot constrain a parameter group (quaternion norm);
    irurueta-geometry: no non-mutating N-plane affine DLT.
