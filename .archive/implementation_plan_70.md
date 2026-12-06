# Implementation Plan

## Task summary

Fix the flaky unit tests in `RANSACEuclideanTransformation2DRobustEstimatorTest`
(`src/test/java/com/irurueta/geometry/estimators/RANSACEuclideanTransformation2DRobustEstimatorTest.java`), which fail
intermittently (~0.25-0.35% per run) e.g. at line 640 (`assertEquals(0.0, p1.distanceTo(p2), ABSOLUTE_ERROR)`).

Root cause: each test turns 20% of exact correspondences into outliers by adding Gaussian error (`STD_ERROR = 100`)
and runs RANSAC with `THRESHOLD = 1.0`. RANSAC keeps the model with the largest consensus. Occasionally an outlier
lands with an error only slightly above (or even below) the threshold; a slightly wrong model can capture it while
keeping every exact inlier within `THRESHOLD`, so RANSAC legitimately prefers it. The estimator is correct; the test
assumption that the exact model always wins is wrong. Raising `ABSOLUTE_ERROR` is not a fix (the deviation is only
bounded by `THRESHOLD`).

Chosen approach (test-only, same family as #34 and #68, see `.archive/implementation_plan_34.md` and
`.archive/implementation_plan_68.md`): generate outliers that are clearly separable from the consensus band, by
resampling any outlier whose error norm is below a safety margin of `10 * THRESHOLD`. Implemented once as a private
helper and applied to the four `estimate_*` tests. No production code changes. Existing retry loops for degenerate
(colinear) draws stay as they are.

Source: GitHub issue #70
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The four `estimate_*` tests in `RANSACEuclideanTransformation2DRobustEstimatorTest` no longer depend on an outlier never landing near the threshold." | Task 1, Task 2 |
| 2 | "0 failures over at least 500 repetitions of each affected test (measured, then the temporary annotation removed)." | Task 3 |
| 3 | "No production code changes; `mvn clean install` (tests plus Checkstyle/PMD/CPD/SpotBugs) stays green." | Task 3.3, Task 4 |
| 4 | "`CHANGELOG.md` gets an entry under `### Fixed` referencing this issue." | Task 4 |

## Current code state

- `src/test/java/com/irurueta/geometry/estimators/RANSACEuclideanTransformation2DRobustEstimatorTest.java`
  - Constants: `THRESHOLD = 1.0` (line 45), `ABSOLUTE_ERROR = 1e-6`, `STD_ERROR = 100.0`, `TIMES = 10`,
    `PERCENTAGE_OUTLIER = 20`.
  - Affected tests, all with the same outlier generation
    (`errorX = errorRandomizer.nextDouble(); errorY = errorRandomizer.nextDouble();` added to the exact output
    point inside `if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER)`):
    - `estimate_whenRefinementIsDisabled_returnsAccurateEstimate` (line 568, outliers ~594, assertion 640)
    - `estimate_whenPointsAreColinearAndRefinementIsDisabled_returnsAccurateEstimate` (line 653, outliers ~694;
      has a `numValid` retry loop)
    - `estimate_whenRefinementIsEnabled_returnsAccurateEstimate` (line 779, outliers ~805, assertion 864)
    - `estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate` (line 877, outliers ~918;
      has a `numValid` retry loop)
  - `GaussianRandomizer errorRandomizer` is created per dataset in each test.
- Production class `src/main/java/com/irurueta/geometry/estimators/RANSACEuclideanTransformation2DRobustEstimator.java`
  delegates to irurueta-numerical's `RANSACRobustEstimator` (inlier-count scoring): unchanged.
- Conventions (CLAUDE.md): `final var` locals; private helpers go after the package-private `@Test` methods
  (Checkstyle visibility ordering); test names `method_whenCondition_expectedResult`; no new package-private
  non-test methods.
- `CHANGELOG.md`: `## [Unreleased]` → `### Fixed` (line ~41), entries for #34 and #68 set the wording style.
- Project type: java-library, Maven (no wrapper), Java 21, JUnit 5. Language key: `java`.

## Implementation steps

### Group 1 (Parallelizable: yes — one task, one file)

- [x] Task 1. Add a well-separated outlier error helper to the test class _(java)_
  - [x] Task 1.1. In `RANSACEuclideanTransformation2DRobustEstimatorTest.java` add a `private static final double
    MIN_OUTLIER_ERROR = 10.0 * THRESHOLD;` constant (with a comment explaining why: no single outlier may fall
    close enough to the consensus band to be captured by a slightly wrong model), placed in the private constants
    band.
  - [x] Task 1.2. Add a `private static double[] generateOutlierError(final GaussianRandomizer errorRandomizer)`
    helper in the private method band (after all `@Test` methods and package-private/public overrides): draws
    `errorX`, `errorY` until `Math.hypot(errorX, errorY) >= MIN_OUTLIER_ERROR`, returns `new double[]{errorX,
    errorY}`. Javadoc/comment documents the resampling and that the loop terminates quickly since
    `STD_ERROR = 100 >> MIN_OUTLIER_ERROR` (probability of rejection ~0.5%).

### Group 2 (Parallelizable: no — Task 2 depends on the helper from Task 1 and edits the same file)

- [x] Task 2. Use the helper in the four `estimate_*` tests _(java)_
  - [x] Task 2.1. `estimate_whenRefinementIsDisabled_returnsAccurateEstimate`: replace the two `errorRandomizer
    .nextDouble()` calls with `final var error = generateOutlierError(errorRandomizer);` and use `error[0]`,
    `error[1]`.
  - [x] Task 2.2. Same change in `estimate_whenPointsAreColinearAndRefinementIsDisabled_returnsAccurateEstimate`.
  - [x] Task 2.3. Same change in `estimate_whenRefinementIsEnabled_returnsAccurateEstimate`.
  - [x] Task 2.4. Same change in `estimate_whenPointsAreColinearAndRefinementIsEnabled_returnsAccurateEstimate`.
  - [x] Task 2.5. Confirm no other test in the class generates outliers the old way (`grep -n "errorRandomizer"`);
    apply the helper there too if any is found.

### Group 3 (Parallelizable: no — verifies the result of Group 2)

- [x] Task 3. Verify determinism and the build _(java)_
  - [x] Task 3.1. Temporarily annotate each of the four tests with `@RepeatedTest(500)` (replacing `@Test`) and run
    them through the `iru-gate-runner` agent (`Skill: iru-java-test`, selector
    `RANSACEuclideanTransformation2DRobustEstimatorTest`); expect 0 failures over 500 repetitions each. If a
    failure remains, inspect the dataset (outlier captured vs. other cause) and adjust the margin or the
    assertion's well-conditioning before continuing.
  - [x] Task 3.2. Revert the temporary `@RepeatedTest(500)` annotations back to `@Test` (and any imports added for
    it); `git diff` must show no leftover repetition annotation.
  - [x] Task 3.3. Run `mvn clean install` (via `iru-gate-runner`): tests plus Checkstyle, PMD, CPD and SpotBugs
    green, no production code changed. Run `git checkout --
    src/main/resources/com/irurueta/geometry/build-info.properties` afterwards.

### Group 4 (Parallelizable: yes — one task)

- [x] Task 4. Changelog _(untagged)_
  - [x] Task 4.1. Add an entry under `## [Unreleased]` → `### Fixed` in `CHANGELOG.md`, e.g. "Made the
    `estimate_*` tests of `RANSACEuclideanTransformation2DRobustEstimatorTest` generate outliers well separated
    from the consensus threshold, so an outlier landing near it can no longer be captured by a slightly wrong
    model and fail the tests intermittently (#70)."
