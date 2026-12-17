# Implementation Plan

## Task summary

`LMSERadialDistortionEstimator` (with `setLMSESolutionAllowed(true)`) and `WeightedRadialDistortionEstimator` return wrong
coefficients when points have noise. `RadialDistortionEstimator.fillRows` divides each row of the linear system by its squared
norm, so the points closest to the distortion center get almost all the weight, although they carry the least information.

Goal: solve a true least squares problem (weighted by the user's weights when there are any), and get good conditioning by
scaling columns, which does not change the solution, instead of rows, which does.

Source: GitHub issue #118
Base branch: develop
Evidence: text; target: pr

Reproduced in Java with the current classes (500 points, Gaussian noise, 60 runs; median RMS error of the estimated model
divided by the noise standard deviation; normalised coordinates and pixels with focal length 800 give the same figures):

| Coefficients | LMSE now | Weighted now (equal weights, default 50 points) | Least squares with scaled columns (500 points) |
|---|---|---|---|
| 1 | 155 | 198 | **0.025** |
| 2 | 653 | 842 | **0.048** |
| 3 | 2032 | 4090 | **0.067** |

Choices made on the user's behalf (challenge them in review):
- **Weights keep multiplying the rows**, so each squared residual is multiplied by the squared weight. This is the current
  meaning, so a larger weight still gives more importance. It also makes `1 / sigma` the optimal weight of a point whose noise
  has standard deviation `sigma`: with half of the points having 10 times more noise, the error for 1, 2 and 3 coefficients is
  0.031, 0.068 and 0.096, against 0.048, 0.089 and 0.115 if weights multiplied the squared residuals. It gets documented.
- **Each column is divided by its Euclidean norm**, after applying the weights, and the coefficients are scaled back. The issue
  suggests dividing `r^2` by its maximum, as `RadialDistortionRefiner` does. Both give the same solution, but the column norm
  also makes the system independent of the units of the points and of the scale of the weights, and needs no extra pass over
  the points.
- **`RadialDistortionRefiner` still has its own fit**, because it also needs the covariance. Only its Javadoc changes.
- **`DEFAULT_MAX_POINTS = 50` of the weighted estimator is not changed**: by default it uses only the 50 points with the largest
  weights, so its error is the one of a least squares fit over those 50 points.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "With noisy points, the error of both estimators is comparable to that of an unweighted least squares fit." | unit tests `LMSERadialDistortionEstimatorTest`, `WeightedRadialDistortionEstimatorTest` | Task 1, Task 1.4, Task 1.5 | text |
| 2 | "With exact points, the results do not change, within the tolerance of the existing tests." | unit tests: the existing tests of `com.irurueta.geometry.distortion` and `RadialDistortionRefinerTest` pass without changing their tolerances | Task 1.6, Task 2.4 | text |
| 3 | derived: a larger weight gives more importance to a point, and the exact effect of the weights is documented and tested | unit tests `WeightedRadialDistortionEstimatorTest` | Task 1.3, Task 1.5 | text |
| 4 | derived: `RadialDistortion.setFromPointsAndCenter` and the robust estimators keep working with the new system | unit tests `RadialDistortionTest` and the five robust estimator tests | Task 2.2, Task 2.3 | text |
| 5 | derived: the changelog and the documentation describe the change | `/iru-update-docs` | Task 3 | none |

## Current code state

- `src/main/java/com/irurueta/geometry/distortion/estimators/RadialDistortionEstimator.java`, package-private
  `fillRows(aMatrix, b, counter, distorted, undistorted, weight)` (line 634): fills two rows per point, accumulates `rowNormX`
  and `rowNormY` (sums of squares, right hand side included) and multiplies each row by `weight / rowNorm`. Rows with a zero
  norm (points aligned with the center) are left as zero.
- Its only callers are `LMSERadialDistortionEstimator.estimate()` (weight 1.0) and
  `WeightedRadialDistortionEstimator.estimate()` (`weights[index]`, for the points selected by `WeightSelection`; rows of
  unselected points stay zero). Both then call `com.irurueta.algebra.Utils.solve(aMatrix, b)`.
- `Utils.solve` uses `EconomyQRDecomposer` for non-square systems. Its rank tolerance is 0.0: only an exactly zero diagonal is
  reported as rank deficient, so a column of zeros or a non-finite result must be checked here.
- The system always has at least `2 * numKParams` rows for `numKParams` unknowns, so minimal subsets are overdetermined too.
- `RadialDistortion.setFromPointsAndCenter` and `RadialDistortionRobustEstimator.RobustListener` use
  `LMSERadialDistortionEstimator` with `setLMSESolutionAllowed(false)`. They need no change in their code. The listener adds no
  solution when `estimate()` throws.
- `src/main/java/com/irurueta/geometry/refiners/RadialDistortionRefiner.java` computes an unweighted least squares fit with
  `SvdMultiDimensionLinearFitter`, so it is an independent reference for the tests. Its class Javadoc (lines 57-59) says that
  the LMSE estimator is not used because of the row normalization, which will no longer be true.
- Test helper: `RadialDistortionTestData.generate(random, distortion, minX, maxX, minY, maxY, numPoints, percentageOutliers,
  noiseStd, outlierStd)` in `src/test/java/com/irurueta/geometry/distortion/estimators`.
- Docs: `CHANGELOG.md` (`[Unreleased]`), `docs/modules/ROOT/pages/whats-new.adoc` and `estimators.adoc`
  (`#radial-distortion-estimators`). These classes have not been released in this library yet.
- `.secrets.baseline` has an uncommitted line-number change of the user: do not revert, edit or commit it.

## Implementation steps

Rules for every task: follow `CLAUDE.md` (no `m` prefixes, member order by visibility, `final var`, test names
`methodBeingTested_whenCondition_expectedResult`, no `volatile`), keep the public API, and use fixed random seeds in the new
tests. Run tests through the `iru-gate-runner` agent with `iru-java-test`.

### Group 1 — Estimators

Parallelizable: yes (single task)

- [x] **Task 1. Solve a true least squares problem in the radial distortion estimators** _(java)_
  - Done: `RadialDistortionEstimator` (fillRows without row normalization, new `solve`), both estimators, `RadialDistortionNoiseTestSupport` (new), `LMSERadialDistortionEstimatorTest`, `WeightedRadialDistortionEstimatorTest`. Line coverage 90% / 93% / 96% (base / LMSE / weighted); `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, Javadoc) passes with no new issues. Median RMS error / noise std now (1, 2, 3 coefficients, normalised): 0.016, 0.043, 0.072; before: 105, 1227, 6541.
  - [x] Task 1.1. First add the noisy tests of Task 1.4 and Task 1.5, and check that they fail with the current code.
  - [x] Task 1.2. In `RadialDistortionEstimator.java`, remove the row normalization from `fillRows`: each row and its right hand
    side are only multiplied by `weight`. Add a package-private method shared by both estimators and use it in place of
    `Utils.solve`:

    ```java
    /** Solves the system in the least squares sense, scaling its columns for conditioning. Modifies aMatrix. */
    double[] solve(final Matrix aMatrix, final double[] b) throws AlgebraException, RadialDistortionEstimatorException
    ```

    - Divide each column by its Euclidean norm, call `Utils.solve`, and divide each coefficient by the norm of its column.
    - Throw `RadialDistortionEstimatorException` when a norm is zero or not finite (all the points are at the distortion
      center, or all the weights are zero) or when a coefficient is not finite.
    - In both `estimate()` methods that exception must reach the caller without being wrapped again, and `locked` must still be
      reset in `finally`.
    - Comment why columns are scaled and not rows: scaling rows changes the weight of each point, and so the solution.
  - [x] Task 1.3. Update the Javadoc: `fillRows`; the class Javadoc of both estimators (what is minimised: the sum of squared
    distances between measured and predicted distorted points); and, in `WeightedRadialDistortionEstimator`, the effect of the
    weights (they multiply the residuals, so squared residuals are multiplied by the squared weight; `1 / sigma` is the optimal
    weight; only their relative values matter; only `maxPoints` points are used).
  - [x] Task 1.4. `LMSERadialDistortionEstimatorTest`, with 500 noisy points and no outliers, for 1, 2 and 3 coefficients, in
    normalised coordinates and in pixels (focal length 800, center not at the origin):
    - The RMS error of the estimated model is below 0.2 times the noise standard deviation (median of several fixed seeds).
    - The predicted points match the ones of a `RadialDistortionRefiner` fit over all the points, with a tolerance much smaller
      than the noise.
    - Pixel coordinates with the default intrinsic parameters (focal length 1, so `r^2` is about `1e6`) recover exact
      coefficients, compared through the predicted points.
    - All the points at the distortion center make `estimate()` throw `RadialDistortionEstimatorException`, and the estimator is
      not left locked.
  - [x] Task 1.5. `WeightedRadialDistortionEstimatorTest`:
    - With equal weights and `setMaxPoints(500)`, the two checks of Task 1.4 on accuracy and on matching the refiner.
    - With the default `maxPoints`, the error is below the noise standard deviation.
    - A correspondence with weight 2 gives the same result as the same correspondence repeated 4 times with weight 1.
    - Multiplying all the weights by a constant (e.g. `1e-6` and `1e6`) does not change the result.
    - When half of the points have 10 times more noise, weights `1 / sigma` give a smaller error than equal weights (median of
      several fixed seeds).
    - All weights being zero make `estimate()` throw `RadialDistortionEstimatorException`.
  - [x] Task 1.6. Run the tests of `com.irurueta.geometry.distortion.**`. The existing ones must pass without changes in their
    tolerances.

### Group 2 — Users of the estimators

Parallelizable: yes (single task)

- [x] **Task 2. Check the users of `LMSERadialDistortionEstimator`** _(java)_
  - [x] Task 2.1. In the class Javadoc of `RadialDistortionRefiner`, replace the paragraph about `LMSERadialDistortionEstimator`:
    both now minimise the same cost, and the refiner has its own fit because it uses only the inliers and provides the
    covariance.
  - [x] Task 2.2. `RadialDistortionTest`: with two noisy points, the coefficients set by `setFromPointsAndCenter` have a sum of
    squared distances on those points that does not decrease when any coefficient is slightly changed.
  - [x] Task 2.3. Robust estimators: run their five test classes, which must pass without changes. Add to
    `RANSACRadialDistortionRobustEstimatorTest` a case with noise, outliers and `setResultRefined(false)`, in which the error of
    the best minimal subset is below the noise standard deviation.
  - [x] Task 2.4. Run `mvn clean install` (all the tests, Checkstyle, PMD, CPD, SpotBugs and Javadoc), then restore
    `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 3 — Documentation

Parallelizable: yes (single task)

- [x] **Task 3. Update the documentation**
  - [x] Task 3.1. `CHANGELOG.md`, `[Unreleased]`, next to the other entry about the radial distortion estimators with respect to
    irurueta-ar: the LMSE and weighted estimators no longer divide each row by its squared norm, so their results change (and are
    much more accurate) with noisy points, and do not change with exact ones (#118).
  - [x] Task 3.2. Run `/iru-update-docs` for `whats-new.adoc` (same entry) and for `#radial-distortion-estimators` in
    `estimators.adoc`: what both estimators minimise, the effect of the weights and the default limit of 50 points.
