# Implementation Plan

## Task summary

On colinear data, the refined translation of `PROSACEuclideanTransformation2DRobustEstimator` is occasionally off by up
to ~1e-3 (about 0.7% of datasets) while the rotation stays within 1e-6. #71 only added a retry guard to
`PROSACEuclideanTransformation2DRobustEstimatorTest.estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate`.
This task finds the root cause (test data vs. `EuclideanTransformation2DRefiner`) and, if it is a production issue,
fixes it and removes the guard.

Approach chosen on the user's behalf (challenge during review):
- **Diagnose before changing anything.** The leading hypothesis is that `EuclideanTransformation2DRefiner` fits the
  *distance* `||T(p) - q||` towards 0 (`y[pos] = 0.0`, `residual(...)` returns `distanceTo`). That function is non-smooth
  (like `|x|`) exactly at the exact-data optimum, so Levenberg-Marquardt with a numerical gradient can stall; on colinear
  inliers the translation along the line is the weakest direction. Second hypothesis: plain ill-conditioning along the line.
- **Experiments are temporary** (scratch test class or temporary `@RepeatedTest`, reverted afterwards), as in #70/#71.
- **If the refiner is the cause**, the fix is to fit signed coordinate residuals (`dx`, `dy`) instead of the distance
  (output dimension doubles; `y` stays 0), keeping the public API, the covariance shape (3x3) and the
  `RuntimeException` fallback/`locked` reset in `finally`. The fix lands in the refiner only, so every robust estimator
  using it benefits; the other estimators' Euclidean tests are re-measured.
- **If it is not a production issue** (test data), record the explanation in the test and keep a guard justified by it;
  no production change.
- Dependency note: if the cause is in LM or the gradient estimator of `irurueta-numerical`, the report must say which
  change belongs there so the user can file an issue.

Source: GitHub issue #75
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Root cause identified (test data vs. refiner/production code)." | Task 1, Task 2 |
| 2 | "If it is a production issue, fix it and remove the translation guard from the test." | Task 3, Task 4 |
| 3 | derived: the fix is covered by a deterministic regression test on colinear inliers | Task 3.3 |
| 4 | derived: other Euclidean robust estimators and refiner tests still pass; `mvn clean install` green; CHANGELOG `### Fixed` entry | Task 5 |

## Current code state

- `src/main/java/com/irurueta/geometry/refiners/EuclideanTransformation2DRefiner.java`: `refine(result)` builds
  `x` (numInliers x 6: normalized input and output homogeneous coords), `y` = zeros, and an LM evaluator over params
  `(theta, tx, ty)` returning `residual(...)` (the point distance) with derivatives from `GradientEstimator`.
  `refinementStandardDeviation` comes from the estimator (`PROSAC...getRefinementStandardDeviation()` returns `threshold`, 1.0).
  Covariance is `fitter.getCovar()` (3x3). Failures are wrapped in `RefinerException`.
- `src/test/java/com/irurueta/geometry/refiners/EuclideanTransformation2DRefinerTest.java`: refiner unit tests.
- `src/test/java/com/irurueta/geometry/estimators/PROSACEuclideanTransformation2DRobustEstimatorTest.java:1185`:
  colinear refined test with the translation retry guard (`MAX_TRANSLATION_RETRIES = 2`, `translationRetries`) and a
  comment pointing at #75. Sibling classes: RANSAC, MSAC, LMedS, PROMedS `...EuclideanTransformation2DRobustEstimatorTest`.
- Precedents: `.archive/implementation_plan_70.md`, `.archive/implementation_plan_71.md` (measurement via temporary
  `@RepeatedTest`, ruled out far-from-origin points and captured outliers).
- Stack: Java 21, Maven (no wrapper), JUnit 5; irurueta-algebra 1.5.0, irurueta-numerical 1.7.2. Project type: java-library.

## Implementation steps

### Group 1 — Diagnosis (Parallelizable: yes — a single task)

- [x] Task 1. Reproduce and diagnose the translation error on colinear inliers _(java)_
  - [x] Task 1.1. Unzip the `-sources.jar` of irurueta-numerical 1.7.2 (from `~/.m2`) into the scratchpad and read
        `LevenbergMarquardtMultiDimensionFitter` and `GradientEstimator` (convergence criteria, step control,
        derivative step) to see how they behave when the target residual is exactly 0.
  - [x] Task 1.2. In a temporary scratch test (not committed), generate colinear datasets as the PROSAC test does,
        loop until a failing dataset (translation error > 1e-6, rotation error <= 1e-6) is captured, and record
        its inliers, initial estimate and refined estimate.
  - [x] Task 1.3. For each captured failing dataset run the refiner directly (no PROSAC) and print: initial vs. refined
        error, LM iterations/chi-square if available, the Jacobian conditioning (singular values of the 3-column
        Jacobian at the solution) to confirm or rule out the ill-conditioning hypothesis.
  - [x] Task 1.4. Prototype the coordinate-residual formulation in the scratch test (copy of the refiner) and measure
        the failure rate over a few thousand colinear datasets, against the current refiner on the same seeds.
  - [x] Task 1.5. Delete the scratch code; keep the numbers for the PR description.
  - Findings (5000 seeded colinear datasets; scratch code only in the scratchpad, repo untouched): root cause is the
    refiner's distance residual plus LM's absolute chi-square tol (1e-3, sigma 1.0). Effective failure (translation
    error > 1e-6, refined result kept only if total distance decreases, as `attemptRefine` does): production 1.06%;
    distance with tol 1e-6/1e-9/1e-12: 0.54/0.34/0.16%; signed dx,dy residuals with tol 1e-3: 0.02%, with tol <= 1e-6:
    0.00%. Ill-conditioning ruled out (Jacobian cond median 38, failing cases max 478). irurueta-numerical 1.7.2
    sources jar missing in `~/.m2` (1.7.1 sources used, constants identical). Coordinate formulation needs an extra
    index column in `x` (2*numInliers rows).

### Group 2 — Conclusion (Parallelizable: yes — a single task)

- [x] Task 2. Decide the root cause and record it _(java)_
  - [x] Task 2.1. State the cause (non-smooth distance residual / ill-conditioning / test data / dependency) with the
        Task 1 measurements. If dependency-owned, note the change to request in `irurueta-numerical`.
        - Conclusion: root cause is the PRODUCTION refiner `EuclideanTransformation2DRefiner`. It fits the point distance
          `||T(p)-q||` to 0 (non-smooth residual); LM in `irurueta-numerical` stops early (stop test
          `|dchisq| < max(tol, tol*chisq)`, DEFAULT_TOL=1e-3 absolute, NDONE=4; sigma=1, ~500 inliers).
        - Measurements (5000 seeded colinear datasets): production refiner 1.9% translation failures raw (1.06% as
          `attemptRefine` keeps it); signed dx,dy residuals: 0.02% at tol 1e-3, 0 at tol 1e-6 and tighter. Ill-conditioning
          ruled out (failures max cond 478 vs p99 4169 overall). Refiner also threw `SingularMatrixException` on ~1.2% of
          datasets with an exact initial estimate (falls back to initial). Sets with captured outliers (0.84%) are biased in
          all formulations, but the improved guard returns the initial estimate.
        - Dependency: tolerance behaviour is by design in `irurueta-numerical` (not a bug). Optional enhancement issue to
          request there: a relative or sigma-scaled tolerance option for the LM stop test.
  - [x] Task 2.2. If the cause is test data only: update the guard comment in the PROSAC test with the real explanation
        and skip Groups 3-4 (mark them N/A in the plan).
        N/A - production issue, Groups 3-4 proceed.

### Group 3 — Production fix (Parallelizable: no — Task 3.3 and Task 4 depend on Task 3.1; skipped if Task 2 concludes no production issue)

- [x] Task 3. Fix the refiner _(java)_
  - [x] Task 3.1. In `EuclideanTransformation2DRefiner.java`, make the LM residual vector the signed coordinate
        differences (`T(p) - q` x and y) instead of the distance: `nOutputs = 2 * numInliers`, `y` zeros, evaluator
        index mapped to inlier and component. Keep `totalResidual` (distance-based) for the `errorDecreased` result,
        keep the `... | RuntimeException` catch and the `locked` reset in `finally`, keep the covariance 3x3.
        Do not use `volatile`/synchronization; keep Javadoc complete and members ordered by visibility.
  - [x] Task 3.2. Reuse irurueta dependencies (`Matrix`, LM fitter) rather than a custom solver; if LM cannot take
        vector residuals, justify the alternative in Javadoc and report the missing feature.
  - [x] Task 3.3. Add regression tests in `EuclideanTransformation2DRefinerTest.java`, named
        `refine_whenInliersAreColinear_returnsAccurateTranslation`: deterministic dataset(s) captured in Task 1 (or a
        seeded construction) asserting translation within 1e-6; plus a check that covariance is 3x3.
  - [x] Task 3.4. Delegate running the refiner tests to `iru-gate-runner` (`iru-java-test` with selector
        `EuclideanTransformation2DRefinerTest`).
  - Note: refiner fits signed x/y differences (analytic Jacobian, fitter tol 1e-9); regression tests (seeds 2,4,5,6,7 fail on old code) in EuclideanTransformation2DRefinerTest; 15 tests pass; refiner line coverage 96% (79/82); Checkstyle/PMD/CPD/SpotBugs pass (cpd-exclusions.txt updated).

### Group 4 — Test cleanup and measurement (Parallelizable: no — needs Group 3)

- [x] Task 4. Remove the translation guard and re-measure _(java)_
  - [x] Task 4.1. In `PROSACEuclideanTransformation2DRobustEstimatorTest`, remove the translation retry guard, the
        `translationRetries` counter and `MAX_TRANSLATION_RETRIES` (the rotation guard stays untouched); keep the final
        `assertArrayEquals(translation, translation2, ABSOLUTE_ERROR)`.
  - [x] Task 4.2. Temporarily run the colinear refined test as `@RepeatedTest(N)` (N in the thousands) for PROSAC, then
        RANSAC, MSAC, LMedS and PROMedS Euclidean estimator tests (sequentially, shared `target/`); expect 0 failures;
        revert the temporary annotations.
  - [x] Task 4.3. Delegate running all `*EuclideanTransformation2D*` tests via `iru-gate-runner`.
  - Done: guard, counter, constant and #75 comment removed from PROSAC test; 3000x repeated refined-colinear runs for PROSAC/RANSAC/MSAC/LMedS/PROMedS: 0 failures each (annotations reverted); all *EuclideanTransformation2D* tests: 137 run, 0 failures.

### Group 5 — Wrap-up (Parallelizable: no — needs the previous groups)

- [x] Task 5. Quality gates and changelog _(java)_
  - [x] Task 5.1. Add a `### Fixed` entry to `CHANGELOG.md` (refined Euclidean 2D translation on colinear data, #75).
  - [x] Task 5.2. (4204 tests green, quality gates pass) Run `mvn clean install` (via `iru-gate-runner`) with all quality gates; then
        `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 5.3. (no Antora page mentions the refiner objective; none needed) Update docs if behaviour descriptions mention the refiner objective (`/iru-update-docs`); otherwise note none needed.
