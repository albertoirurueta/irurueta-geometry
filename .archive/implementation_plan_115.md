# Implementation Plan

## Task summary

#112 moved the lens distortion model and the non-robust radial distortion estimators from irurueta-ar to this library. The
robust ones (RANSAC, LMedS, MSAC, PROSAC, PROMedS) are still in irurueta-ar, so other libraries cannot use them without
depending on it.

Goal: move them to `com.irurueta.geometry.distortion.estimators`, following the conventions of the robust estimators of this
library, and decide whether a final refinement over the inliers is worthwhile.

Source: GitHub issue #115
Base branch: develop
Evidence: text; target: pr

Choices made on the user's behalf (challenge them in review):
- **Refinement is worthwhile, and is enabled by default** like in every other robust estimator here (`DEFAULT_REFINE_RESULT =
  true`, `setResultRefined(false)` disables it). Simulation with 500 points, 20% outliers and Gaussian noise (median over 60
  runs of the RMS error of the estimated model, divided by the noise standard deviation):

  | Case | Best minimal subset | `LMSERadialDistortionEstimator` over inliers | Plain least squares over inliers |
  |---|---|---|---|
  | normalised, 2 coefficients | 0.25 | 267 | **0.058** |
  | pixels (focal 800), 1 coefficient | 0.18 | 46 | **0.030** |
  | pixels (focal 800), 2 coefficients | 0.26 | 196 | **0.059** |
  | pixels (focal 800), 3 coefficients | 0.47 | 2915 | **0.097** |

- **`LMSERadialDistortionEstimator` is not used to refine.** `RadialDistortionEstimator.fillRows` divides each row by its
  *squared* norm, which gives almost all the weight to the points closest to the center. Its existing behaviour is not changed
  by this ticket (proposed as a separate issue).
- **The refinement is a linear fit, not Levenberg-Marquardt:** `distort` is linear in the coefficients when the center and
  intrinsics are fixed, so `SvdMultiDimensionLinearFitter` (irurueta-numerical) gives the optimum in one step, plus the
  covariance. The center and intrinsics are not refined.
- **New public class `com.irurueta.geometry.refiners.RadialDistortionRefiner`**, next to the other refiners.
- **Two defects of irurueta-ar are fixed while moving:**
  1. `numKParams` is never given to the inner estimator and subsets always have 2 points, so `setNumKParams(3)` silently
     returns 2 coefficients.
  2. Intrinsics that cannot be inverted (e.g. focal length 0) are only logged, and the estimation goes on with the default
     ones. Now `estimate()` throws `RobustEstimatorException`.
- The public API of the moved classes is otherwise the same (constructors, constants, `create` overloads, default thresholds).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The five robust methods recover `k1` and `k2` from correspondences with outliers, with and without a distortion center and intrinsic parameters." | unit tests of the five estimators, for the three configurations of Task 3.2 | Task 2, Task 3.2 | text |
| 2 | "The existing irurueta-ar tests of these classes are ported and pass." | unit tests: the six ported test classes | Task 3.1 | text |
| 3 | "The irurueta-ar calibration tests still pass using the moved classes." | run `com.irurueta.ar.calibration.**` in a scratch copy of irurueta-ar that uses the moved classes | Task 5 | text |
| 4 | derived: the refinement over inliers reduces the error with noisy points, can be disabled, and never makes `estimate()` fail | unit tests `RadialDistortionRefinerTest` and the five estimator tests | Task 1, Task 3.3 | text |
| 5 | derived: the estimators return as many coefficients as `numKParams` (1, 2 and 3) | unit tests of the five estimators | Task 2.2, Task 3.3 | text |
| 6 | derived: the documentation says that robust versions exist, and irurueta-ar#41 is told | `/iru-update-docs`; manual: read the comment draft | Task 6, Task 7 | none |

## Current code state

- **Sources to move**, in the sibling checkout `../irurueta-ar` (branch `develop`; read only, never modify or build there):
  `src/main/java/com/irurueta/ar/calibration/estimators/` `RadialDistortionRobustEstimator` (abstract, 956 lines),
  `RadialDistortionRobustEstimatorListener` and `RANSAC…`, `LMedS…`, `MSAC…`, `PROSAC…`,
  `PROMedSRadialDistortionRobustEstimator`. Each one has its own copy of the same anonymous listener. `locked` is `volatile`,
  which PMD rejects here. Tests with matching names under `src/test/java`, except for the listener, use `testXxx` names.
- **Target package** `com.irurueta.geometry.distortion.estimators` has `RadialDistortionEstimator` (base),
  `LMSERadialDistortionEstimator`, `WeightedRadialDistortionEstimator`, listener, type and exception. With
  `setLMSESolutionAllowed(false)` the LMSE estimator uses exactly `numKParams` points, its `getMinNumberOfMatchedPoints()`.
- **Pattern to follow** in `com.irurueta.geometry.estimators`: `ProjectiveTransformation2DRobustEstimator` (`refineResult`,
  `keepCovariance`, `covariance`, `inliersData`) and `LineCorrespondenceProjectiveTransformation2DRobustEstimator` (shared
  inner class `RobustListener implements PROMedSRobustEstimatorListener, MSACRobustEstimatorListener` and `attemptRefine`),
  with its five subclasses, which only override `getThreshold()`/`getQualityScores()` of the listener and implement
  `getRefinementStandardDeviation()`.
- **Refiners** in `com.irurueta.geometry.refiners`: `Refiner<T>` -> `InliersDataRefiner<T>` ->
  `PairMatchesAndInliersDataRefiner<T, S1, S2>` (samples, inliers, covariance, listener).
  `LineCorrespondenceProjectiveTransformation2DRefiner` shows the usual structure.
- **`RadialDistortion.distort`:** `x_d = x_u + (x_u - c) * (k1 r^2 + k2 r^4 + ...)`, with `r` the norm of `K^-1 x_u`. The center
  may be `null` (the origin).
- **Docs:** `docs/modules/ROOT/pages/estimators.adoc` section `#radial-distortion-estimators` says "which are *not* robust" and
  "Robust versions are not included in this library"; `lens-distortion.adoc` links to it.
- `.secrets.baseline` has an uncommitted line-number change of the user: do not revert, edit or commit it.

## Implementation steps

Rules for every task: follow `CLAUDE.md` (no `m` prefixes, member order by visibility, `final var`, test names
`methodBeingTested_whenCondition_expectedResult`, no `volatile`, documented constructors, license header, single-thread note in
class Javadoc). Run tests through the `iru-gate-runner` agent with `iru-java-test`.

### Group 1 — Refiner

Parallelizable: yes (single task)

- [x] **Task 1. Add `RadialDistortionRefiner`** _(java)_ — implemented, tests in RadialDistortionRefinerTest (23 tests; 100% line, 95.7% branch coverage of RadialDistortionRefiner); full `mvn install` with Checkstyle/PMD/CPD/SpotBugs and Javadoc green, no quality issues left
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/refiners/RadialDistortionRefiner.java`, `public class
    RadialDistortionRefiner extends PairMatchesAndInliersDataRefiner<RadialDistortion, Point2D, Point2D>`, where `samples1` are the
    undistorted points and `samples2` the distorted ones. Same constructors and accessors as the other refiners
    (no-argument, with `BitSet` inliers, with `InliersData`; `get`/`setRefinementStandardDeviation`).
  - [x] Task 1.2. `refine(RadialDistortion result)` fits the coefficients of the initial estimation (as many as it has) with
    `SvdMultiDimensionLinearFitter` over the inliers, two rows per point and without weights, so it minimises the sum of squared
    distances between measured and predicted distorted points. Keep center and intrinsics.
    - For conditioning, divide `r^2` by its maximum `R2` over the inliers: the row for the x coordinate is
      `(x_u - c_x) * (r^2 / R2)^i`, the target is `x_d - x_u`, and then `k_i = a_i / R2^i`. The covariance is scaled the same way:
      `cov(k_i, k_j) = cov(a_i, a_j) / R2^(i + j)`.
    - Compute the normalised radius with `K^-1` from the intrinsics of the initial estimation, with `Utils.inverse` (not once per
      point). Do not modify the points of the caller.
    - Throw `RefinerException` when there are no coefficients, when the inliers give fewer points than coefficients, when all of
      them are at the center (`R2 = 0`), or when a coefficient is not finite.
    - Return whether the total squared residual decreased. Wrap checked and unchecked exceptions in `RefinerException`, reset
      `locked` in `finally`, and notify the listener as the other refiners do.
  - [x] Task 1.3. Class Javadoc: the cost function, why it is linear, and why `LMSERadialDistortionEstimator` is not used.
  - [x] Task 1.4. Add `RadialDistortionRefinerTest`: constructors and accessors; not ready; locked during the listener calls;
    exact points recover the coefficients from a perturbed initial estimation, for 1, 2 and 3 coefficients, in normalised
    coordinates and in pixels with intrinsics, with and without center; noisy points reduce the squared residual; outliers
    marked as such are ignored; covariance kept, and consistent in scale with the one obtained by simulation or by the direct
    formula `sigma^2 (A^T A)^-1`; each `RefinerException` case.

### Group 2 — Robust estimators

Parallelizable: no — the base class and its five subclasses reference each other (`create`), and the tests need all of them

- [x] **Task 2. Move the robust estimators** _(java)_ — seven classes added in distortion/estimators (listener, base with inner RobustListener and attemptRefine, five subclasses); line coverage 90-96%, branch 90-100%; full `mvn clean verify` (Checkstyle/PMD/CPD/SpotBugs) and `javadoc -Dshow=private` green; cpd-exclusions.txt: 12 radial sets + 9 re-split sets added, 2 stale sets removed
  - [x] Task 2.1. Move `RadialDistortionRobustEstimatorListener` unchanged except for the package.
  - [x] Task 2.2. Move `RadialDistortionRobustEstimator`:
    - `locked` without `volatile`; add the single-thread note.
    - Add `DEFAULT_REFINE_RESULT = true`, `DEFAULT_KEEP_COVARIANCE = false`, `isResultRefined`/`setResultRefined`,
      `isCovarianceKept`/`setCovarianceKept`, `getCovariance`, `getInliersData`, `protected abstract double
      getRefinementStandardDeviation()`.
    - Keep `MIN_NUMBER_OF_POINTS = 2` and the static `areValidPoints`. `isReady()` also requires at least `numKParams` points.
    - Add the shared inner class `RobustListener` (pattern above) in place of the five anonymous copies. It holds the reused
      `LMSERadialDistortionEstimator`, the subsets and the test point. `getSubsetSize()` returns `numKParams`.
      `estimatePreliminarSolutions` uses only the subset (the old code also set the whole list first, with no effect).
      It is built before locking and receives `numKParams` and the intrinsics; if they are not valid, `estimate()` throws
      `RobustEstimatorException` with the cause. Subsets without a solution add none.
    - Add `attemptRefine(RadialDistortion)` with `RadialDistortionRefiner`, which returns its input when the refinement fails
      (catch `... | RuntimeException`) or does not improve.
  - [x] Task 2.3. Move the five subclasses on top of `RobustListener`, keeping their constructors, constants and thresholds. RANSAC,
    MSAC and PROSAC: follow their `…LineCorrespondenceProjectiveTransformation2DRobustEstimator` counterparts, including
    `setComputeAndKeepInliersEnabled`/`ResidualsEnabled` where those have them. LMedS and PROMedS: refinement standard deviation
    `max(estimatedThreshold, stopThreshold)`. Clear `inliersData` and `covariance` before each estimation.
  - [x] Task 2.4. Share code before adding lines to `cpd-exclusions.txt`; add them only for the public API duplication that is
    inherent to the robust estimator families.
- [x] **Task 3. Tests of the robust estimators** _(java)_ — six test classes plus RadialDistortionTestData helper, 191 tests, all green over repeated runs
  - [x] Task 3.1. Port `RadialDistortionRobustEstimatorTest` and the five `…RadialDistortionRobustEstimatorTest`, renamed to the
    naming convention and split where a test covers several cases (e.g. one per `create` overload). Keep the numeric tolerances.
  - [x] Task 3.2. For each of the five methods, recover `k1` and `k2` with 20% outliers in three configurations: no center (focal
    length 1), with center, and with center, focal lengths and skew in pixels (e.g. focal 800, center (320, 240), `k1 = -0.2`,
    `k2 = 0.05`).
  - [x] Task 3.3. For each method: 1 and 3 coefficients give 1 and 3 coefficients with the right values; `isReady()` is `false` with
    fewer points than coefficients; invalid intrinsics throw `RobustEstimatorException` and leave the instance unlocked;
    refinement enabled, disabled, and with covariance. With noise, the accumulated error over repeated runs with a fixed seed
    is lower with refinement than without it.

### Group 3 — Global checks

Parallelizable: yes (Task 5 works in a scratch copy, after Task 4 is green)

- [x] **Task 4. Full build and Javadoc** _(java)_
  - [x] Task 4.1. Run `mvn clean install` with all quality gates and `mvn javadoc:javadoc -Dshow=private`. Fix every violation.
  - [x] Task 4.2. Restore `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).
- [x] **Task 5. Check compatibility with irurueta-ar** (scratch copy only, nothing committed)
  - [x] Task 5.1. Copy `../irurueta-ar` (without `target` and `.git`) into a new directory of the session scratchpad. Set there
    irurueta-geometry `1.7.0-SNAPSHOT`, algebra `1.7.0`, numerical `1.8.0-SNAPSHOT`, statistics and sorting `1.4.2`. Record a
    baseline of `com.irurueta.ar.calibration.**` with its own classes.
  - [x] Task 5.2. In the copy, delete the model, the non-robust and the robust estimators with their tests, fix imports and `catch`
    clauses (see the migration notes in irurueta-ar#41), and run the same tests. A failure also present in the baseline is not
    caused by this change. If a test fails only because of the default refinement, report it instead of hiding it.
  - [x] Task 5.3. Write down the source changes that irurueta-ar needs.

### Group 4 — Documentation

Parallelizable: yes (different files)

- [x] **Task 6. Documentation** — run `/iru-update-docs`
  - [x] Task 6.1. `estimators.adoc`, section `#radial-distortion-estimators`: remove that robust versions are not included; describe
    the five methods, default method and thresholds, the subset size (`numKParams`), the linear refinement over inliers and how
    to disable it, with an example. Add the refiner to the lists of key classes or refiners that name them. `lens-distortion.adoc`:
    mention the robust estimators in the sentence that links to that section.
  - [x] Task 6.2. Add entries to `CHANGELOG.md` (`[Unreleased]`, Added) and `whats-new.adoc` (Unreleased): moved classes, refiner,
    and the differences with irurueta-ar (`numKParams`, invalid intrinsics, refinement by default).
  - [x] Task 6.3. Build the site with `/iru-build-docs`.
- [x] **Task 7. Draft the comment for irurueta-ar#41** — include in the final report, in English, a draft that says: the robust
  estimators moved too, their new package, the differences with irurueta-ar, and the result of Task 5. Do not post it: it is
  published after the user confirms it.
