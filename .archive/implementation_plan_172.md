# Implementation Plan

## Task summary

`RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimator` counts outlier planes as inliers when the input planes are
not normalized, so it can return a wrong camera or no covariance.

**Cause.** `LinePlaneCorrespondencePinholeCameraRobustEstimator.singleBackprojectionResidual` returns `1 - |dot product|`
but only normalizes the back-projected plane. An input plane with a large norm gives a strongly negative residual, and
`RANSACRobustEstimator` (irurueta-numerical) accepts any residual that is not above the threshold.

Choices made:

- **Divide the dot product by the norm of the input plane**, as
  `PlaneCorrespondenceEuclideanTransformation3DRobustEstimator.getResidual` does, instead of calling `Plane.normalize()`,
  which would modify the caller's plane.
- **A plane whose parameters are all zero keeps its current residual, 1.0**, instead of becoming `NaN`.
- **Only this residual changes.** All the residuals passed to RANSAC in this library were checked (last suggestion of the
  issue): the others are absolute values, distances, or dot products with both sides normalized. The private copy of the
  method in `LinePlaneCorrespondencePinholeCameraRefiner` always receives normalized planes.
- **The 200-scene runs of AC2 are done from a scratch harness**, not committed, because refining is slow. The committed
  tests cover 30 scenes for the inliers and 10 for the covariance.

Source: GitHub issue #172
Base branch: develop
Evidence: text; target: pr

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. With planes that are not normalized, RANSAC reports no outlier as an inlier in the seeded scenes above." | seeded unit test over 30 scenes in the RANSAC test class | Task 1.1, Task 2.1, Task 2.2 | text |
| 2 | "AC2. RANSAC keeps the covariance in 200 of 200 seeded scenes, with and without a suggested aspect ratio." | seeded unit test over 10 scenes, and a scratch harness over 200 scenes | Task 1.1, Task 2.3, Task 3 | text |
| 3 | "The residual of a line/plane correspondence does not depend on the norm of the input plane" (expected behaviour), "without modifying the caller's plane" | unit tests of `singleBackprojectionResidual` | Task 1 | text |

## Current code state

- `src/main/java/com/irurueta/geometry/estimators/LinePlaneCorrespondencePinholeCameraRobustEstimator.java`, line 544:
  `protected double singleBackprojectionResidual(PinholeCamera, Line2D, Plane)`. Its only caller is `computeResidual` in
  `DLTLinePlaneCorrespondencePinholeCameraRobustEstimator` (line 525), shared by the five robust methods.
- `DLTLinePlaneCorrespondencePinholeCameraEstimator` normalizes in place the planes and lines of each sampled subset, and
  the refiners normalize those of the inliers. So today the residual of a plane can change during a run. This in-place
  normalization is existing behaviour and stays out of scope.
- `RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`: `THRESHOLD = 1e-12`, `TIMES = 10`. #171 widened 9
  of its loops to `10 * TIMES`. The other loops at `10 * TIMES` were already so before #171.
- `estimate_whenSeeded_returnsSameResult` normalizes its planes, so it does not cover the bug.

## Implementation steps

### Group 1 — Fix and unit tests of the residual

Parallelizable: yes

- [x] **Task 1. Make the residual independent of the norm of the input plane** _(java)_ — tests in LinePlaneCorrespondencePinholeCameraRobustEstimatorTest (4 residual tests, plus `attemptRefine_whenNoInliersData_returnsProvidedCamera` for branch coverage). Class coverage 97.4% lines, 81.6% branches; `mvn clean install` passes (10066 tests, 0 failures, 3 skipped) with no new Checkstyle/PMD/SpotBugs/Javadoc issues.
  - [x] Task 1.1. In `LinePlaneCorrespondencePinholeCameraRobustEstimator.singleBackprojectionResidual`:
    ```java
    // the norm of the plane is removed here (instead of calling Plane#normalize) so that the provided instance is
    // never modified
    final var norm = Math.sqrt(a * a + b * b + c * c + d * d);
    final var dotProduct = Math.abs(a * residualTestPlane.getA() + ...);
    return norm > 0.0 ? 1.0 - dotProduct / norm : 1.0;
    ```
    Update its Javadoc: 0 for equal planes, 1 for orthogonal ones, sign and norm of the plane are ignored, and the
    plane is not modified. Signature and visibility do not change.
  - [x] Task 1.2. In `LinePlaneCorrespondencePinholeCameraRobustEstimatorTest` (same package, so the protected method is
    accessible) add seeded tests:
    - `singleBackprojectionResidual_whenPlaneIsScaled_returnsSameResidual`: scales such as `1e-3`, `-1.0` and `300.0`.
    - `singleBackprojectionResidual_whenPlaneIsNotNormalized_doesNotModifyPlane`: same four parameters and
      `isNormalized()` still false.
    - `singleBackprojectionResidual_whenPlaneIsOutlierWithLargeNorm_returnsValueBetweenZeroAndOne`.
    - `singleBackprojectionResidual_whenPlaneIsZero_returnsOne`.

### Group 2 — RANSAC tests

Parallelizable: no — Task 3 measures the result, and Task 2 edits a single test class

- [x] **Task 2. Cover the bug in `RANSACDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`** _(java)_ — implemented in that test class (3 tests, scene helper, 9 loop bounds restored); 59 tests in the class pass. `mvn clean jacoco:prepare-agent install` passes (10069 tests, 0 failures, 3 skipped), 0 Checkstyle violations, no PMD/CPD/SpotBugs/Javadoc failures. Coverage: `LinePlaneCorrespondencePinholeCameraRobustEstimator` 97.4% lines, 81.6% branches; `RANSACDLT...RobustEstimator` (not changed) 88.9% lines, 55.0% branches.
  - [x] Task 2.1. Add a `private` helper that builds a seeded scene like those of the `estimate_*` tests (500 to 1000
    correspondences, 20% outliers with `STD_ERROR`, exact inliers, planes not normalized) and also gives which samples are
    outliers.
  - [x] Task 2.2. Add `estimate_whenPlanesAreNotNormalized_reportsNoOutlierAsInlier`: seeds 1 to 30 (scene seed = estimator
    seed), without refinement. Assert that no outlier is in `getInliersData().getInliers()`, and that at least one plane
    given to the estimator was not normalized.
  - [x] Task 2.3. Add `estimate_whenPlanesAreNotNormalized_keepsCovariance` and
    `estimate_whenPlanesAreNotNormalizedAndAspectRatioIsSuggested_keepsCovariance`: seeds 1 to 10, refinement and
    covariance enabled. Assert a non-null covariance in every scene.
  - [x] Task 2.4. Check that the tests of Tasks 2.2 and 2.3 fail without the fix of Task 1.1 (then restore it).
    Result: with the residual's return reverted to `1.0 - dotProduct`, the 3 tests failed (3 run, 3 failures):
    `reportsNoOutlierAsInlier` at seed 1, `keepsCovariance` at seed 8 and `...AspectRatioIsSuggested_keepsCovariance`
    at seed 1. A scratch harness over the same scenes counted, without the fix: inliers test, 30 of 30 seeds failing and
    4220 of 4306 outliers reported as inliers; covariance, 2 of 10 seeds without it (8, 10); with the aspect ratio
    suggested, 10 of 10 without it; in both covariance runs 1439 of 1459 outliers were inliers. With the fix: 0 failing
    seeds and 0 outliers among the inliers in the three runs. The fix was restored (file identical to before).
  - [x] Task 2.5. Restore the loop bounds that #171 widened (`git show dbc09bae3 -- <file>`): `TIMES` in the tests with
    refinement (not fast) and no suggestion, aspect ratio, principal point, rotation or center suggested, and in the one
    with fast refinement and center suggested; `2 * TIMES` in those with fast refinement and no suggestion, aspect ratio
    or rotation suggested. Do not touch the loops that already used `10 * TIMES` before #171.
- [x] **Task 3. AC2: measure 200 seeded scenes** _(java)_ — measured with a scratch harness, no code changes. The 9 tests of Task 3.2 only require at least one covariance per loop, so their 0 failures say nothing about how often the estimate is accurate.
  - [x] Task 3.1. From a harness in the scratchpad (not committed), run seeds 1 to 200 with refinement and covariance, with
    and without the aspect ratio suggested. Expect 200 of 200 covariances and no outlier among the inliers in both runs.
    Record the figures here, whatever they are.
    Result (seeds 1 to 200, scene seed = estimator seed, refinement and covariance enabled, scenes and estimator built by
    the test class's `createSeededScene` and `createSeededEstimator`; 149958 samples, 29515 outliers, 120443 inliers):
    without suggestion, 200 of 200 covariances, 0 outliers among the inliers, 120443 inliers reported, 0 estimation
    errors. With the aspect ratio suggested, the same: 200 of 200, 0 outliers, 120443 inliers, 0 errors.
  - [x] Task 3.2. With the same harness, or by repeating the class, run the 9 tests of Task 2.5 at least 50 times with no
    failure. If any fails because of the restored bound, keep `10 * TIMES` in that test and record it here.
    Result: 200 runs per test, 0 failures, so all 9 restored bounds are kept. A run is one full execution of the test
    method (its whole loop), invoked by reflection on a new test class instance from the harness (one JVM per method,
    not through Surefire); the data comes from unseeded randomizers, so it is new in every run.
    Failures / runs: `RefinementIsEnabled` 0/200, `AspectRatioIsSuggestedAndRefinementIsEnabled` 0/200,
    `PrincipalPointIsSuggestedAndRefinementIsEnabled` 0/200, `RotationIsSuggestedAndRefinementIsEnabled` 0/200,
    `CenterIsSuggestedAndRefinementIsEnabled` 0/200, `CenterIsSuggestedAndFastRefinementIsEnabled` 0/200,
    `FastRefinementIsEnabled` 0/200, `AspectRatioIsSuggestedAndFastRefinementIsEnabled` 0/200,
    `RotationIsSuggestedAndFastRefinementIsEnabled` 0/200.

### Group 3 — Documentation and full build

Parallelizable: no — Task 5 checks the result of the other tasks

- [x] **Task 4. Update changelog and documentation** — `CHANGELOG.md`, `whats-new.adoc`, `pinhole-camera-estimators.adoc`; Antora site builds (exit 0, no warnings in the log). Documentation only, no tests.
  - [x] Task 4.1. `CHANGELOG.md`, `[Unreleased]`, `### Fixed`: entry for #172. Also correct the #167 entry, which says
    that the RANSAC tests try up to 100 scenes because the covariance cannot be estimated in about half of them: the cause
    was this bug.
  - [x] Task 4.2. `docs/modules/ROOT/pages/whats-new.adoc`, `== Unreleased`: bug fix entry with a link to #172.
  - [x] Task 4.3. `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`, "Residuals as implemented", line/plane row: add
    that the norm of the input plane is ignored and that the plane is not modified. `estimators.adoc` line 138 (residuals
    are never negative) is now true for this estimator, up to rounding, and needs no change. Run `/iru-update-docs` only for
    these pages.
- [x] **Task 5. Run the whole build** _(java)_ — `mvn clean jacoco:prepare-agent install` passes: 10069 tests, 0 failures, 0 errors, 3 skipped; Checkstyle 0, SpotBugs 0, no PMD/CPD/Javadoc failures. Coverage: overall 95.9% lines, 91.9% branches; `LinePlaneCorrespondencePinholeCameraRobustEstimator` 97.4% / 81.6%; `RANSACDLT...RobustEstimator` 88.9% / 55.0%.
  - [x] Task 5.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc), delegated to `iru-gate-runner`.
  - [x] Task 5.2. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`. Leave the user's
    uncommitted changes in `.secrets.baseline` and `docs/package-lock.json` as they are and out of any commit.

## Out of scope

- `RANSACRobustEstimator` in **irurueta-numerical** should take the absolute value of the residuals, as
  `MSACRobustEstimator` and `PROSACRobustEstimator` do, or document that they must be non-negative. It needs an issue in
  that repository.
- The in-place normalization of the caller's planes and lines by the DLT estimator and the refiners.
