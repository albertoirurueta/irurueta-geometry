# Implementation Plan

## Task summary

Issue #92 collects four problems that broke the two last `Develop` workflow runs
([48258342562](https://github.com/albertoirurueta/irurueta-geometry/actions/runs/48258342562) and
[48275729364](https://github.com/albertoirurueta/irurueta-geometry/actions/runs/48275729364)). Only the second is
deterministic; the others are intermittent.

1. **Invalid test Javadoc breaks `mvn site`** (deterministic). `MetricTransformation2DTest` line 1730 has an
   `@return` comment on the `void` test `fromMatrix_whenAsMatrixRoundTrip_restoresScaleRotationAndTranslation`. It
   belongs to the private helper `createRandomTransformation()` (line ~1930); #81 inserted tests between them.
2. **Flaky `MSACLine2DRobustEstimatorTest.estimate_whenValidData_returnsExpectedEstimate`** (about 1% of runs). The
   default confidence (0.99) lets MSAC stop before sampling the exact line. Measured earlier: 16 and 28 failures per
   2000 runs now, 8 with outliers kept at least `10 * THRESHOLD` away (the #70 approach), 0 with
   `estimator.setConfidence(0.999999)`.
3. **UPnP skewness bug** (production defect, causes the flaky `LMedSUPnP…` test and, more often, `PROMedSUPnP…`).
   `UPnPPointCorrespondencePinholeCameraEstimator.buildM()` writes `alpha * skewness` in the second column of each
   block, but UPnP solves for `(x, y, z/f)`, so the coefficient must be `alpha * skewness / f`. Skewness is applied
   about `f` times too large, so exact points give a biased camera (median reprojection error 0.061 px at p50 with
   skewness in ±0.001, against 1e-10 px with zero skewness). EPnP is correct (it multiplies each row by its known
   focal length).
4. **UPnP and EPnP `estimate()` can leave `locked` set** when no solution is found (`bestSolution == null`) or when
   an unchecked exception is thrown. Reproduced with six identical 2D points (both) and collinear 2D points (UPnP).

Approach chosen (no user decision needed):

- Fixes 1 and 2 are test-only. Fix 2 follows the #34/#60/#70 precedent: fix the test, measure with a temporary
  `@RepeatedTest`, then revert it.
- Fix 3 keeps the linear UPnP method and iterates on the skewness: solve with `skewRatio = 0`, take the estimated
  focal length `f`, rebuild `M` with `skewness / f` and solve again until the ratio is stable. A prototype did this
  and passed all 269 existing `*UPnP*` tests, with 0 failures in 20,000 scenes for LMedS and PROMedS UPnP (down
  from 9 of 32,000 and 3 of 3,000) and far fewer iterations (293 → 3 and 5000 → 1). It only iterates when
  `skewness != 0`, and notifies the listener's start and end once.
- Fix 4 resets `locked` in a `finally` block, as `CLAUDE.md` requires.
- The strict `assertEquals(TIMES, numValidCameras)` checks in `LMedSUPnP…Test` (line ~1050) and
  `PROMedSUPnP…Test` (line ~1381) stay as they are: relaxing them would hide the UPnP bug. `PROSACEPnP…Test`
  (line ~1861) is not affected (0 failures in 20,000 scenes) and needs no change.
- No dependency gaps found: nothing is written here that irurueta-algebra or irurueta-numerical already offer, so
  there is no issue to file in those repositories.

Source: GitHub issue #92
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`mvn site -Djacoco.skip -DskipTests -P '!extras'` succeeds." | Task 1, Task 7 |
| 2 | "The MSAC test has 0 failures in at least 2000 repetitions" | Task 2, Task 5 |
| 3 | "... and the LMedS and PROMedS UPnP tests in at least 500 (temporary `@RepeatedTest`, reverted afterwards)." | Task 3, Task 5 |
| 4 | "UPnP recovers the camera from exact points with non-zero skewness, with a regression test that fails on the current code." | Task 3.1, Task 3.2 |
| 5 | "UPnP and EPnP are unlocked after a failed estimation, with tests." | Task 4 |
| 6 | "Production changes are limited to sections 3 and 4, and the public API is unchanged." | Task 3, Task 4 |
| 7 | "`mvn clean install` passes, and the `Develop` workflow is green after merging." | Task 7 (workflow result is only observable after the merge) |

## Current code state

- `src/main/java/com/irurueta/geometry/estimators/UPnPPointCorrespondencePinholeCameraEstimator.java`
  - `estimate()`: sets `locked = true` and calls `listener.onEstimateStart(this)` inside a `try` that only catches
    `AlgebraException` (resetting `locked`), then runs `computeWorldControlPointsAndPointConfiguration()`,
    `computeBarycentricCoordinates()`, `buildM()`, `solveNullspace()`, `generalSolution1()` and, if
    `nullspaceDimension2Allowed`, `generalSolution2()`. It picks `pickBestPlanarSolution()` or `pickBestSolution()`,
    calls `listener.onEstimateEnd(this)`, throws `PinholeCameraEstimatorException` when `bestSolution == null`
    (without resetting `locked`), otherwise sets `locked = false` and returns `attemptRefine(bestSolution.camera)`.
  - `buildM()` (private): second column of each control-point block is `alpha * skewness`; `skewness`,
    `horizontalPrincipalPoint` and `verticalPrincipalPoint` are instance fields (setters throw `LockedException`).
    `Solution.camera` holds an intrinsic parameters object whose `getHorizontalFocalLength()` throws
    `NotAvailableException`.
- `EPnPPointCorrespondencePinholeCameraEstimator.estimate()`: same structure and the same `locked` defect (lines
  ~286-335). `buildM()` is correct there (rows are multiplied by the known focal length).
- `AbstractPnPPinholeCameraEstimator`: shared `Solution`, `pickBestSolution()`, `pickBestPlanarSolution()`,
  `solveNullspace()`. Not changed. Plans `.archive/implementation_plan_53.md`, `_54.md` and `_57.md` describe its
  planar threshold, SVD tolerance and mirror handling; do not disturb them. Plan 54 warns that UPnP also estimates
  the focal length, so changes to its solution handling can break existing tests.
- `UPnPPointCorrespondencePinholeCameraRobustEstimator` (and its LMedS/PROMedS/RANSAC/MSAC/PROSAC subclasses)
  reuses one non-robust UPnP instance across samples and swallows `GeometryEstimatorException | RuntimeException`
  from `estimate()`, so a leaked lock makes every later sample fail silently.
- Tests: `UPnPPointCorrespondencePinholeCameraEstimatorTest` (uses a `PinholeCameraEstimatorListener` that counts
  start/end calls and asserts exactly one of each, 42 tests; random skewness in ±0.001 with `ABSOLUTE_ERROR` 1e-5
  checks), `EPnPPointCorrespondencePinholeCameraEstimatorTest`, `LMedSUPnP…RobustEstimatorTest` (flaky test at line
  ~868; scene loop skips scenes whose focal length is off by more than `VERY_LARGE_ABSOLUTE_ERROR` = 0.1),
  `PROMedSUPnP…RobustEstimatorTest` (strict assertion at line ~1381).
- `src/test/java/com/irurueta/geometry/MetricTransformation2DTest.java`: misplaced comment at line 1730;
  `createRandomTransformation()` at line ~1930.
- `src/test/java/com/irurueta/geometry/estimators/MSACLine2DRobustEstimatorTest.java`: the flaky test (line ~342)
  builds the estimator with `new MSACLine2DRobustEstimator(this, pointsWithError)` then
  `estimator.setThreshold(THRESHOLD)` (`THRESHOLD = 1.0`, `STD_ERROR = 100.0`, `PERCENTAGE_OUTLIER = 20`,
  `TIMES = 10`); the failing assertion is at line 394.
- Docs: `docs/modules/ROOT/pages/whats-new.adoc` (lines ~72-77 describe earlier UPnP/EPnP fixes) and
  `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc` (UPnP section). `CHANGELOG.md` has an `[Unreleased]`
  section with `### Fixed`.
- Conventions to follow (`CLAUDE.md`): no `m` prefix on fields; members ordered public → protected → package-private
  → private; `final var` for locals; test names `methodBeingTested_whenCondition_expectedResult`, package-private,
  helpers `private` after the `@Test` methods; no `volatile`; reset `locked` in `finally`; "refinement failed"
  fallbacks keep catching `RuntimeException`; never commit
  `src/main/resources/com/irurueta/geometry/build-info.properties`
  (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` after each build).

## Implementation steps

### Group 1 — Test-only fixes (Parallelizable: yes)

Tasks 1 and 2 edit different test files and do not depend on each other.

- [x] Task 1. Fix the misplaced Javadoc in `MetricTransformation2DTest` _(java)_ — MetricTransformation2DTest only; tests pass, no new Checkstyle/PMD/CPD/SpotBugs issues (test-only, coverage n/a).
  - [x] Task 1.1. In `src/test/java/com/irurueta/geometry/MetricTransformation2DTest.java`, move the comment
    `Creates a random metric transformation. @return a random metric transformation.` (line ~1727-1731) from the
    `@Test` method `fromMatrix_whenAsMatrixRoundTrip_restoresScaleRotationAndTranslation` to the private helper
    `createRandomTransformation()`, directly above its declaration. The `@Test` method gets no Javadoc (the existing
    "no comment" Javadoc warnings are not errors).
  - [x] Task 1.2. Check that no other test in the file or the test sources has a `@return` on a `void` method:
    `javadoc -Xdoclint:all` over `src/test/java` must report no `error:` lines (warnings are fine). Run it on a
    scratch copy or with `mvn -q javadoc:test-javadoc` and inspect only errors.
- [x] Task 2. Make `MSACLine2DRobustEstimatorTest.estimate_whenValidData_returnsExpectedEstimate` deterministic — MSACLine2DRobustEstimatorTest only; tests pass, no new quality issues (test-only, coverage n/a).
  _(java)_
  - [x] Task 2.1. In `src/test/java/com/irurueta/geometry/estimators/MSACLine2DRobustEstimatorTest.java`, add a
    constant `private static final double CONFIDENCE = 0.999999;` (in the constants band, keeping access order) and
    call `estimator.setConfidence(CONFIDENCE);` right after `estimator.setThreshold(THRESHOLD);` (line ~358), with a
    one-line comment: with `THRESHOLD = 1.0` and most points near the origin, a wrong line can reach a large
    consensus, and the default confidence (0.99) stops MSAC before the exact line is sampled.
  - [x] Task 2.2. Keep the outlier generation and the asserts unchanged (measured: confidence alone gives 0 failures
    in 2000 runs). Do not change the production class.

### Group 2 — UPnP skewness (Parallelizable: yes — single task)

- [x] Task 3. Fix the skewness coefficient in `UPnPPointCorrespondencePinholeCameraEstimator` _(java)_
  - [x] Task 3.1. Add a regression test to
    `src/test/java/com/irurueta/geometry/estimators/UPnPPointCorrespondencePinholeCameraEstimatorTest.java`, named
    `estimate_whenSkewnessIsNotZeroAndPointsAreExact_returnsAccurateEstimate`: build a camera with focal length
    ~120, a skewness large enough to expose the bug (for example `5.0`, so `skewness / f ≈ 0.04`), principal point
    in 90–100, rotation and center as in the neighbouring tests, project 6–100 exact random points
    (`MIN_POINTS`…`MAX_POINTS`), set `estimator.setSkewness(...)` and the principal point, and assert focal length
    (both axes), skewness, principal point, camera center and rotation with `ABSOLUTE_ERROR` (1e-5), plus that the
    reprojection error of every point is below `1e-5`. Run it **before** the production change and confirm it
    fails on the current code (record the failure in the task note). Add a sibling test with 6 points exactly
    (the robust estimator's subset size), `estimate_whenSkewnessIsNotZeroAndSixExactPoints_returnsAccurateEstimate`.
    Place both before the `private` helpers and keep the listener counters asserted (one start, one end).
  - [x] Task 3.2. In `UPnPPointCorrespondencePinholeCameraEstimator.java`, change the way `buildM()` and `estimate()`
    cooperate:
    - Add a `private double skewnessRatio;` field (skewness divided by the focal length, `0.0` on the first pass)
      and make `buildM()` use `alpha * skewnessRatio` instead of `alpha * skewness`.
    - In `estimate()`, keep one `computeWorldControlPointsAndPointConfiguration()` / `computeBarycentricCoordinates()`
      call and the single `onEstimateStart` / `onEstimateEnd` notifications. Wrap `buildM()`, `solveNullspace()`,
      the two solution generators and the best-solution pick in a loop that runs once when `skewness == 0.0` and at
      most `MAX_SKEWNESS_ITERATIONS` (private constant, e.g. 12) times otherwise. After each pass, read the best
      solution's `getHorizontalFocalLength()` (it throws `NotAvailableException`: stop iterating and keep the
      current best solution if it does), compute `ratio = skewness / f`, stop if the ratio is not finite, its
      absolute value is above `0.1`, or it changed by less than a relative `1e-12` since the previous pass, else
      store it in `skewnessRatio` and repeat. Reset `skewnessRatio = 0.0` at the start of each `estimate()` call.
    - Do not change public/protected signatures. Add a short Javadoc/comment explaining the `skewness / f`
      derivation (`x + (s/f)·y + (u0 − u)·z/f = 0`) and why the focal length is estimated iteratively. Keep
      `private` members in the private band.
  - [x] Task 3.3. Run `UPnPPointCorrespondencePinholeCameraEstimatorTest`, the five `*UPnP*RobustEstimatorTest`
    classes and `UPnPPointCorrespondencePinholeCameraRobustEstimatorTest` through `iru-gate-runner` (selector
    `*UPnP*`); all existing tests (269 in the prototype) and the new ones must pass.
  - Note: both regression tests failed before the change (focal length 881.7 vs 115.2 expected; 550.6 vs 128.5) and pass after; all `*UPnP*` tests pass; `mvn clean install` passes (6446 tests, Checkstyle/PMD/CPD/SpotBugs clean); UPnP estimator 91% line / 83% branch coverage.

### Group 3 — Lock handling (Parallelizable: yes — single task)

Task 4 edits the same `estimate()` method and test class as Task 3, so it runs after Group 2.

- [x] Task 4. Reset `locked` in `finally` in `UPnP…Estimator.estimate()` and `EPnP…Estimator.estimate()` _(java)_
  - Done: tests in UPnP/EPnP estimator tests (coincident-point tests failed before the fix); full `mvn clean verify` passes with 0 Checkstyle/PMD/CPD/SpotBugs violations.
  - [x] Task 4.1. Add tests first. In `UPnPPointCorrespondencePinholeCameraEstimatorTest`:
    `estimate_whenAllImagePointsCoincide_throwsPinholeCameraEstimatorExceptionAndIsNotLocked` (six identical 2D
    points) and `estimate_whenImagePointsAreCollinear_isNotLockedAfterFailure` (six collinear 2D points; the
    current UPnP throws `PinholeCameraEstimatorException` for them, so assert the exception and
    `assertFalse(estimator.isLocked())`; if a future change makes it succeed the test should accept both outcomes
    and still assert unlocked). In `EPnPPointCorrespondencePinholeCameraEstimatorTest`:
    `estimate_whenAllImagePointsCoincide_throwsPinholeCameraEstimatorExceptionAndIsNotLocked`. Each also calls
    `estimator.setLists(...)` with valid data after the failure and checks it succeeds (no `LockedException`).
    Confirm all three fail on the current code.
  - [x] Task 4.2. In both `estimate()` methods, wrap everything after the `isLocked()`/`isReady()` checks in
    `try { … } finally { locked = false; }`, remove the scattered `locked = false` assignments, and keep the
    exceptions and listener order (`onEstimateEnd` before the `bestSolution == null` check) unchanged. Call
    `attemptRefine(bestSolution.camera)` after the `try`/`finally` block so it still runs with the estimator
    unlocked, as today (if `attemptRefine` is shown not to need the unlocked state, it may stay inside; verify
    with the existing refinement tests). Unchecked exceptions are not caught here, only guarded by `finally`.
  - [x] Task 4.3. Run the `*UPnP*` and `*EPnP*` test classes through `iru-gate-runner`.

### Group 4 — Measurement and documentation (Parallelizable: yes)

Task 5 only touches test annotations temporarily (and reverts them); Task 6 touches documentation files.

- [x] Task 5. Measure flakiness over many repetitions _(java)_ - 0 failures: MSAC 2000, LMedS UPnP 500, PROMed UPnP 500 repetitions; annotations reverted.
  - [x] Task 5.1. Temporarily replace `@Test` with `@RepeatedTest(2000)` on
    `MSACLine2DRobustEstimatorTest.estimate_whenValidData_returnsExpectedEstimate`; run it with `mvn -o -q test
    -Dquality.skip=true -Dtest=...` through `iru-gate-runner`; expect 0 failures.
  - [x] Task 5.2. Temporarily replace `@Test` with `@RepeatedTest(500)` on
    `LMedSUPnP…RobustEstimatorTest.estimate_whenGeneralConfigurationAndNoSuggestion_returnsEstimatedPinholeCamera`
    and on `PROMedSUPnP…RobustEstimatorTest.estimate_whenGeneralNoSuggestion_returnsExpectedEstimate`; expect 0
    failures. If any fails, stop and report the failing scene instead of relaxing assertions.
  - [x] Task 5.3. Revert every temporary annotation (`git diff` must show no `@RepeatedTest`) and the build-info
    file.
- [x] Task 6. Update `CHANGELOG.md` and the Antora pages _(no tag)_ - CHANGELOG, whats-new, pinhole-camera-estimators edited; iru-update-docs left to iru-code.
  - [x] Task 6.1. `CHANGELOG.md`, `## [Unreleased]` → `### Fixed`: entries (each referencing #92) for the UPnP
    skewness bug (`UPnPPointCorrespondencePinholeCameraEstimator` now applies `skewness / f`, so cameras with
    non-zero skewness are estimated accurately), the UPnP/EPnP `locked` leak after failed estimations, and the
    flaky `MSACLine2DRobustEstimatorTest` and invalid test Javadoc (the last two as one short test-only line).
  - [x] Task 6.2. `docs/modules/ROOT/pages/whats-new.adoc`: add a 🐛 bullet for the UPnP skewness fix and the lock
    fix next to the earlier UPnP/EPnP entries (lines ~72-77), following the page's format.
  - [x] Task 6.3. `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`: in the UPnP section, state that with a
    non-zero skewness the solution is refined iteratively with `skewness / f`; keep the algorithm-page template from
    `notation.adoc` and run `/iru-update-docs` for the code changes of this branch.

### Group 5 — Final validation (Parallelizable: yes — single task)

- [x] Task 7 (done except 7.4, pending merge). Full build and quality gates _(java)_
  - [x] Task 7.1. Through `iru-gate-runner`: `mvn clean install` (unit tests, Checkstyle, PMD, CPD, SpotBugs, at
    `verify`) must pass.
  - [x] Task 7.2. Through `iru-gate-runner`: `mvn site -Djacoco.skip -DskipTests -P '!extras'` must pass (this is the
    step that failed in run 48275729364).
  - [x] Task 7.3. Run `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`, then
    `git status` and confirm only the intended files changed (two production estimators, their tests, the two
    robust-estimator tests only if changed, `MetricTransformation2DTest`, `MSACLine2DRobustEstimatorTest`,
    `CHANGELOG.md`, docs).
  - [ ] Task 7.4. After the PR is merged, confirm the `Develop` workflow is green (cannot be checked before the
    merge). NOTE: left unchecked on purpose; not verifiable before merge.
