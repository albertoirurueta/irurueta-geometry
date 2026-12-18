# Implementation Plan

## Task summary

Only `RadialDistortion` can be estimated from point correspondences. The other six lens distortion models of
`com.irurueta.geometry.distortion` can only be used with parameters that are already known.

Goal: add, in `com.irurueta.geometry.distortion.estimators`, a least squares, a weighted and five robust estimators (RANSAC, LMedS,
MSAC, PROSAC, PROMedS) that find the parameters of `BrownConradyDistortion`, `KannalaBrandtDistortion`,
`ThinPrismFisheyeDistortion`, `DivisionDistortion`, `RationalDistortion` and `FieldOfViewDistortion` from pairs of distorted and
undistorted points in normalised coordinates.

Source: GitHub issue #116
Base branch: develop
Evidence: text; target: pr

Decided by the user:
- **One generic set of estimators, selected by `DistortionKind`**, instead of 7 classes per model (42 in total). `estimate()` returns
  a `NormalizedDistortion`, which callers cast when they need typed getters.
- **All six models in a single pull request**, which closes #116.

Choices made on the user's behalf (challenge them in review):
- **No common parent with `RadialDistortionEstimator`.** It has a center, intrinsic parameters and a variable number of coefficients,
  which these models do not have. Its public API does not change, and only its linear solver is shared. `BROWN_RADIAL_DISTORTION` is
  rejected by the new estimators with `IllegalArgumentException`.
- **The minimum number of points is not half the number of parameters.** The radial coefficients only appear in the component of the
  equations along the radius, so each point gives a single equation for them (ranks checked numerically,
  except for the field of view model, whose minimum is derived from its equation):

  | Model | Parameters | Minimum points | Why |
  |---|---|---|---|
  | `BrownConradyDistortion` | 5 | 3 | 3 radial coefficients |
  | `KannalaBrandtDistortion` | 4 | 4 | 4 radial coefficients |
  | `ThinPrismFisheyeDistortion` | 8 | 6 | perpendicular equations only give `p2 + sx1` and `p1 + sy1`; 6 unknowns are left for the radial ones |
  | `DivisionDistortion` | 1 | 1 | |
  | `RationalDistortion` | 8 | 6 | 6 radial coefficients, once `p1`, `p2` are known from the perpendicular equations |
  | `FieldOfViewDistortion` | 1 | 1 | not at `r = 0` nor `r = 0.5`, where the distorted radius does not depend on `omega` |

- **`RationalDistortion` is not refined only from the linear solution, as the issue proposes.** With 500 points and noise of standard
  deviation `1e-4` or more, the linear solution had a non-positive denominator at some of the points in practically every simulation, so
  it cannot be a starting point. Starting Levenberg-Marquardt at the Brown-Conrady fit (`k4 = k5 = k6 = 0`, always valid) gave an error of
  0.12 to 0.15 times the noise. The linear solution is still used as a second start when it is valid, because with exact points it is
  exact (`1e-16`, against `2e-8` from the other start). The result with the smallest cost is kept.
- **`DivisionDistortion` uses only the linear solution**, as the issue proposes: its error is 0.02 to 0.04 times the noise.
- **`FieldOfViewDistortion` is solved for `q = omega^2`**, because the derivative with respect to `omega` is zero at `omega = 0`.
- **Robust subsets have 2 more points than the minimum by default**, configurable with `setPreliminarySubsetSize`. With 20% outliers,
  RANSAC and refinement, the median error over the noise falls from 1.39 to 0.24 for Brown-Conrady (3 and 5 points), from 0.24 to 0.12
  for Kannala-Brandt (4 and 6) and from 0.32 to 0.20 for thin prism (6 and 8), with a similar number of iterations.
- **Default thresholds suit normalised coordinates**: `DEFAULT_THRESHOLD = 5e-3` (4 pixels with a focal length of 800) and
  `DEFAULT_STOP_THRESHOLD = 1e-3`. The `1.0` of the radial estimators is meant for pixels.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Each estimator recovers the parameters (or an equivalent mapping, for `RationalDistortion`) from exact correspondences." | unit tests of the fitters, of the two non-robust estimators and of the five robust ones, for the six kinds | Task 1.6, Task 2.3, Task 3.3, Task 4.6, Task 6.5 | text |
| 2 | "Rows with a zero norm, such as points aligned with the distortion center, do not produce `NaN`." | unit tests with points at the origin and on the axes, and with all points at the origin | Task 1.6, Task 2.3, Task 3.3, Task 4.6 | text |
| 3 | "Points with larger weights have more influence in the weighted estimators." | unit test `WeightedDistortionEstimatorTest` | Task 4.6 | text |
| 4 | "The robust estimators work with a documented proportion of outliers." | unit tests with 20% outliers, for each method and kind; the proportion is in the Javadoc and the docs | Task 6.4, Task 6.5, Task 8 | text |
| 5 | derived: "Document the estimators and the minimum number of points of each one." | `/iru-update-docs` and Javadoc build | Task 4.1, Task 7, Task 8 | none |
| 6 | derived: the API and results of `RadialDistortionEstimator` do not change | unit tests: the existing tests of `com.irurueta.geometry.distortion` pass unchanged | Task 1.2, Task 7 | text |
| 7 | derived: with noisy points the error of every model is below the noise | unit tests with fixed seeds | Task 4.6, Task 6.5 | text |

## Current code state

- **Models** (`src/main/java/com/irurueta/geometry/distortion/`): the six extend `NormalizedDistortion` (public `distort(Point2D, Point2D)`;
  `distort(double, double, double[])` is protected). `Distortion.create(kind, parameters)` builds any of them, and
  `DistortionKind.getNumParameters()` gives the number of parameters. `distort` throws `DistortionException` where a model is not defined.
- **Radial estimators** (`distortion/estimators/`): `RadialDistortionEstimator` has the package-private
  `solve(Matrix, double[])` (column scaling, `EconomyQRDecomposer`, `RANK_TOLERANCE = 1e-12`), and `LMSERadialDistortionEstimator` and
  `WeightedRadialDistortionEstimator` (with `WeightSelection`, `maxPoints`, `sortWeights`) use it.
- **Robust pattern**: `RadialDistortionRobustEstimator` (shared inner `RobustListener`, `attemptRefine`, `getRefinementStandardDeviation`) and
  its five subclasses. Refiners extend `PairMatchesAndInliersDataRefiner` in `com.irurueta.geometry.refiners`, such as
  `RadialDistortionRefiner`, which is in another package and so cannot see package-private classes of the estimators.
- **irurueta-numerical 1.8.0-SNAPSHOT**: `LevenbergMarquardtMultiDimensionFitter`, `LevenbergMarquardtMultiVariateFitter`,
  `BrentSingleRootEstimator`, `JacobianEstimator`, `WeightSelection`. Two limits of its Levenberg-Marquardt solver matter here:
  - The degrees of freedom are samples minus parameters, without counting the outputs of each sample. With the multivariate fitter, 8 or
    fewer points and 8 parameters make `chisq` infinite or negative. Use the multidimension fitter with two samples per point.
  - The convergence tolerance is also absolute (`max(tol, tol * chisq)`), so residuals must be scaled to have `chisq` close to 1.
- **Tests**: `RadialDistortionTestData` and `RadialDistortionNoiseTestSupport` in `src/test/java/com/irurueta/geometry/distortion/estimators`.
- **Docs**: `docs/modules/ROOT/pages/estimators.adoc` (`#radial-distortion-estimators`, Key classes), `lens-distortion.adoc`,
  `whats-new.adoc`, `CHANGELOG.md`.
- `.secrets.baseline` has an uncommitted line-number change of the user: do not revert, edit or commit it.

## Implementation steps

Rules for every task: follow `CLAUDE.md` (no `m` prefixes, member order by visibility, `final var`, test names
`methodBeingTested_whenCondition_expectedResult`, no `volatile`, documented constructors, license header, single-thread note in class
Javadoc). Do not modify the points of the caller. Use fixed random seeds in tests. Run tests through the `iru-gate-runner` agent with
`iru-java-test`.

### Group 1 — Common fitting code and linear models

Parallelizable: yes (single task)

- [x] **Task 1. Add the model fitters and the linear ones** _(java)_
  - Done: 8 new main classes in `distortion/estimators`, 7 test classes (4 fitter tests x 10 tests via `AbstractDistortionFitterTest`); line coverage 100% on the fitters (`DistortionLinearSolver` 22/23 lines), `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs) and `javadoc -Dshow=private` clean, 7364 tests pass.
  - [x] Task 1.1. Create the package-private `DistortionFitter` in `distortion/estimators`. It only works with arrays, so that each model
    adds only its equations:

    ```java
    abstract class DistortionFitter {
        abstract DistortionKind getKind();
        abstract int getMinNumberOfPoints();
        /** Parameters that fit the n first points. Residuals are multiplied by the weights. */
        abstract double[] fit(double[] ux, double[] uy, double[] dx, double[] dy, double[] weights, int n)
                throws DistortionEstimatorException;
    }
    ```

    Add the public `DistortionEstimatorException` (like `RadialDistortionEstimatorException`).
  - [x] Task 1.2. Move the body of `RadialDistortionEstimator.solve` to a package-private `DistortionLinearSolver`, and keep `solve` as a
    delegate with the same exceptions, so its tests pass unchanged.
  - [x] Task 1.3. Create `LinearDistortionFitter`: two rows per point, built by an abstract method of each model, multiplied by the weight
    and solved with `DistortionLinearSolver`. Points with zero weight give rows of zeros. It throws `DistortionEstimatorException` when the
    system is degenerate or a parameter is not finite.
  - [x] Task 1.4. Create `BrownConradyDistortionFitter`, `KannalaBrandtDistortionFitter` and `ThinPrismFisheyeDistortionFitter`. The two
    fisheye ones first map the point to `(u, v) = (x, y) atan(r) / r` (the identity at `r = 0`). For Brown-Conrady the rows are:

    ```
    x: [x r^2, x r^4, 2 x y, r^2 + 2 x^2, x r^6]   target: x_d - x
    y: [y r^2, y r^4, r^2 + 2 y^2, 2 x y, y r^6]   target: y_d - y
    ```
  - [x] Task 1.5. Create `DivisionDistortionFitter`: coefficient `x_u r_d^2`, target `x_d - x_u`, and the same for `y`. Document that it
    minimises this algebraic residual and not the distance between distorted points.
  - [x] Task 1.6. Tests of each fitter: exact points recover the parameters; the minimum number of points is enough and one less throws;
    points at the origin and on the axes are accepted without `NaN`; all the points at the origin, or all the weights zero, throw.

### Group 2 — Non-linear models

Parallelizable: yes (different files)

- [x] **Task 2. Add `RationalDistortionFitter`** _(java)_
  - Done: `RationalDistortionFitter` and `RationalDistortionFitterTest` (23 tests); line coverage about 93%; `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs) and `javadoc -Dshow=private` clean.
  - [x] Task 2.1. Compute the starting points:
    - Brown-Conrady fit with `k4 = k5 = k6 = 0`.
    - Linear solution in two steps, exact for exact points: `p1` and `p2` from the perpendicular equation
      `x y_d - y x_d = r^2 (p1 x - p2 y)`; then, with the tangential part `T` subtracted,
      `(x_d - T_x) - x = x (k1 r^2 + k2 r^4 + k3 r^6) - (x_d - T_x)(k4 r^2 + k5 r^4 + k6 r^6)`, and the same for `y`. Discard it when it
      fails or a denominator is not positive at a point with non-zero weight.
  - [x] Task 2.2. Refine each start with `LevenbergMarquardtMultiDimensionFitter`, with two samples per point (the third dimension of a
    sample selects the coordinate), the analytic Jacobian, and standard deviations of `s / weight`, where `s` is the RMS weighted residual of
    the start. Skip points with zero weight. Skip the refinement when `s` is negligible. Evaluate to `NaN` where the denominator is not
    positive, which makes the solver reject the step. If the refinement fails (`... | RuntimeException`), keep its start. Return the
    candidate with the smallest weighted cost. Comment why the multidimension fitter and the scaling are needed.
  - [x] Task 2.3. Tests, comparing distorted points and not parameters: exact points (also with 6, 7 and 8 points), several sets of
    parameters (one with `k4`…`k6` equal to zero); 500 points with noise of `1e-4`, `1e-3` and `1e-2`, with an error below half the noise and a
    positive denominator at all the points; fewer than 6 points throw; points at the origin.
- [x] **Task 3. Add `FieldOfViewDistortionFitter`** _(java)_
  - Done: `FieldOfViewDistortionFitter` and `FieldOfViewDistortionFitterTest` (19 tests); line coverage about 93%; `mvn clean install` and `javadoc -Dshow=private` clean. Series used for `q < 1e-3`.
  - [x] Task 3.1. Minimise over `q = omega^2`, in `[0, pi^2)`, the sum of squared weighted distances between distorted points. Evaluate the
    cost on a coarse grid, and find the root of its derivative between the neighbours of the smallest value with
    `BrentSingleRootEstimator`. The result is `omega = 0` when the minimum is at the first value and the derivative there is not negative.
    Keep the upper limit strictly below `pi`.
  - [x] Task 3.2. Near `q = 0` use the series of the distorted radius,
    `r_d = r (1 + q (1/12 - r^2/3) + q^2 (1/120 - r^2/12 + r^4/5) + ...)`, for the derivative, which otherwise loses precision. Throw
    `DistortionEstimatorException` when no point with non-zero weight has a radius other than `0` and `0.5`.
  - [x] Task 3.3. Tests: `omega` from `0` to `3` recovered from exact points, including `0` and `1e-3`, and from a single point with a radius
    below and above `0.5`; noisy points; points at the origin; all the points at `r = 0.5` throw; derivative checked with differences.

### Group 3 — Non-robust estimators

Parallelizable: yes (single task)

- [x] **Task 4. Add the least squares and weighted estimators** _(java)_
  - Done: `DistortionEstimator`, `DistortionEstimatorListener`, `DistortionEstimatorType`, package-private `DistortionFitterFactory`, `LMSEDistortionEstimator`, `WeightedDistortionEstimator`; tests `LMSEDistortionEstimatorTest`, `WeightedDistortionEstimatorTest`, helper `DistortionTestData` (reuses `DistortionFitterTestSupport`); line coverage 100% LMSE, ~96% weighted and base; `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs) and `javadoc -Dshow=private` clean.
  - [x] Task 4.1. Create the public abstract `DistortionEstimator`: constructor with a `DistortionKind`, `getKind`/`setKind`, `setPoints`,
    `getDistortedPoints`, `getUndistortedPoints`, listener, `isLocked`, `isReady`, `getMinNumberOfPoints()`, static
    `getMinNumberOfPoints(DistortionKind)`, `abstract NormalizedDistortion estimate()`, `getType()` and static `create` overloads. A null kind or
    `BROWN_RADIAL_DISTORTION` throws `IllegalArgumentException`, whose message names `RadialDistortionEstimator`. The class Javadoc has the
    table of minimum points. Changing the kind keeps the points, and `isReady()` checks the minimum of the current kind.
  - [x] Task 4.2. Create `DistortionEstimatorListener` and `DistortionEstimatorType`, like the radial ones, and the package-private factory
    of fitters by kind.
  - [x] Task 4.3. Create `LMSEDistortionEstimator`, which uses all the points with weight 1.
  - [x] Task 4.4. Create `WeightedDistortionEstimator`, with the weights, `maxPoints` (50 by default, at least the minimum of the kind) and
    `sortWeights` of `WeightedRadialDistortionEstimator`. Document that weights multiply the residuals, so `1 / sigma` is the optimal one.
  - [x] Task 4.5. `estimate()` resets `locked` in `finally`, and only throws `DistortionEstimatorException` for numerical failures.
  - [x] Task 4.6. Tests: constructors, accessors, not ready and locked cases; for each kind, exact points, points at the origin, and 500
    noisy points with an error below half the noise. Weighted ones: equal weights give the LMSE result; a weight of 2 equals repeating a
    point 4 times (Brown-Conrady); scaling all the weights does not change the result; increasing the weight of a wrong point moves the
    result towards it; with half of the points having 10 times more noise, `1 / sigma` is better than equal weights. Add a shared
    `DistortionTestData` helper that generates points for any kind.

### Group 4 — Refiner

Parallelizable: yes (single task)

- [x] **Task 5. Add `DistortionRefiner`** _(java)_
  - Done: `refiners/DistortionRefiner` and `DistortionRefinerTest` (42 tests); line coverage about 95% (70/74, plus 7/9 in the Jacobian listener); `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs) and `javadoc -Dshow=private` clean, 7551 tests pass.
  - [x] Task 5.1. Create `refiners/DistortionRefiner.java`, `extends PairMatchesAndInliersDataRefiner<NormalizedDistortion, Point2D, Point2D>`,
    with undistorted points as `samples1` and distorted ones as `samples2`, and the constructors and `refinementStandardDeviation` of
    `RadialDistortionRefiner`.
  - [x] Task 5.2. `refine(result)` fits the inliers with `LMSEDistortionEstimator`, sets the parameters of `result` (of the same kind as the
    initial estimation, otherwise `RefinerException`), and returns whether the sum of squared distances decreased. Points that the initial
    estimation cannot distort count as an infinite error.
  - [x] Task 5.3. With `keepCovariance`, compute `sigma^2 (J^T J)^-1` with `JacobianEstimator`. When it cannot be computed (for example with
    `omega = 0`), leave the covariance `null` and keep the refined result. Document that the covariance of `RationalDistortion` can be very
    large, because different parameters give the same mapping.
  - [x] Task 5.4. Tests: every kind; outliers ignored; residual decreases with noise; covariance equal to the direct formula for a linear
    model; covariance not available; different kinds; too few inliers; listener and locked state.

### Group 5 — Robust estimators

Parallelizable: yes (single task)

- [x] **Task 6. Add the robust estimators** _(java)_
  - Done: `DistortionRobustEstimatorListener`, `DistortionRobustEstimator` and the five `RANSAC`/`LMedS`/`MSAC`/`PROSAC`/`PROMedS` `DistortionRobustEstimator` classes; tests of the base class and of each method (`DistortionRobustEstimatorTest` and five more, 179 tests) plus the helper `DistortionRobustTestSupport`; line coverage 90% to 99% (branches 90% to 100%); `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs) and `javadoc -Dshow=private` clean, 7730 tests pass; 23 lines added to `cpd-exclusions.txt` for the robust estimator families.
  - Deviations: (1) `attemptRefine` repeats the refinement up to 10 times, selecting again the inliers of the refined model (threshold 3x, 2x, then 1x the nominal one); PROSAC stops early with few inliers, and refining only once gave errors of 0.01 or more in about 3% of the runs. LMedS and PROMedS use 3x their estimated threshold as nominal one. (2) The random sampling of irurueta-numerical cannot be seeded, and about 0.3% to 1% of the PROSAC runs (Brown-Conrady, rational) still end with a poor model, so the noisy tests tolerate one failure among 3 runs per kind. (3) The error is measured on points where the estimated model is defined (at least 99%).
  - [x] Task 6.1. Create `DistortionRobustEstimatorListener` and the abstract `DistortionRobustEstimator`, with the kind, points, listener,
    progress delta, confidence, iterations, quality scores, refinement (enabled by default), covariance, inliers data and `create` overloads of
    `RadialDistortionRobustEstimator`, without center, intrinsics or `numKParams`. `DEFAULT_ROBUST_METHOD` is PROMedS.
  - [x] Task 6.2. Add `getPreliminarySubsetSize`/`setPreliminarySubsetSize`: by default the minimum of the kind plus 2; a smaller value than
    the minimum throws `IllegalArgumentException`; `setKind` restores the default. `isReady()` requires that many points.
  - [x] Task 6.3. Shared inner `RobustListener`: fits each subset with a reused `LMSEDistortionEstimator` (a failure adds no solution), and
    computes the distance between distorted points, or `Double.MAX_VALUE` when the model cannot distort the point. `attemptRefine` uses
    `DistortionRefiner` and returns its input when it fails (`... | RuntimeException`) or does not improve.
  - [x] Task 6.4. Create `RANSAC…`, `LMedS…`, `MSAC…`, `PROSAC…` and `PROMedSDistortionRobustEstimator` on top of it, with the default thresholds
    of the Task summary. Document that they are tested with 20% outliers, and that LMedS and PROMedS need less than 50%.
  - [x] Task 6.5. Tests of the base class and of the five methods: for each kind, 20% outliers with exact inliers recover the model (distorted
    points for `RationalDistortion`), and with noise the error is below the noise; refinement enabled, disabled and with covariance;
    subset size; constructors, accessors, not ready and locked cases. Repeat the run several times to check that it is stable and not slow.

### Group 6 — Global checks

Parallelizable: yes (single task)

- [x] **Task 7. Full build** _(java)_
  - [x] Task 7.1. Run `mvn clean install` and `mvn javadoc:javadoc -Dshow=private`, and fix every violation. Share code before adding lines to
    `cpd-exclusions.txt`; add only those for the duplication inherent to the robust estimator families.
  - [x] Task 7.2. Restore `src/main/resources/com/irurueta/geometry/build-info.properties` with `git checkout --`.

### Group 7 — Documentation

Parallelizable: yes (single task)

- [x] **Task 8. Update the documentation** — run `/iru-update-docs`
  - [x] Task 8.1. `estimators.adoc`: new section about these estimators, with the cost function, the table of minimum points, how each model
    is solved, the subset size, the default thresholds, the proportion of outliers and an example. Update Key classes.
  - [x] Task 8.2. `lens-distortion.adoc`: link to that section, and explain that the parameters of `RationalDistortion` are not unique.
  - [x] Task 8.3. Entries in `CHANGELOG.md` (`[Unreleased]`, Added) and `whats-new.adoc`.
  - [x] Task 8.4. Build the site with `/iru-build-docs`.
- [x] **Task 9. Report the limits found in irurueta-numerical**
  - [x] Task 9.1. In the final report, describe the two limits of `LevenbergMarquardtSolver` listed in "Current code state" (degrees of freedom
    of the multivariate fitter, absolute tolerance), so that the user can file them in that repository. Do not file them.
