# Implementation Plan

## Task summary

`LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest.estimate_whenResultNotRefined_returnsEstimatedPinholeCamera`
fails for about 4 of every 100,000 random scenes. The estimator does what it is asked to do; the threshold used by the
test is wrong for this residual.

**Cause.** The residual of a line/plane correspondence is `1 - |cos(angle)|`, which grows with the *square* of the angle:
`STOP_THRESHOLD = 1e-5` accepts planes 0.26 degrees apart, and all the planes of the scene are close to each other. A
subset of 4 samples with one outlier can therefore give a wrong camera whose *median* residual is below the stop
threshold. LMedS then stops, as documented, and returns it. With scene seed 6520 this happens on the first iteration:
median residual 8.48e-6, 477 of 953 inliers, maximum plane error 0.64. RANSAC, PROSAC and PROMedS have the same weakness.

Choices made:

- **Tighten the test threshold from `1e-5` to `1e-12`, in the five sibling test classes.** Inliers have no noise, so a
  correct camera is far below it. No assertion tolerance changes (R2 of the issue).
- **`1e-12` and not `1e-9`** (decided by the user after the first run of Task 3): with `1e-9` a subset of 4 clean samples
  can still give a slightly inaccurate camera that is accepted. With scene and estimator seed 15621, PROMedS stops at the
  first subset (no outliers, median residual 3.0e-11, maximum plane residual 2.4e-8) and the focal length is off by 1.32,
  above the tolerance of 1.0. In 60,000 seeded scenes PROMedS fails in 2 with `1e-5`, 1 with `1e-9` and 0 with `1e-12`;
  with `1e-12` none of the five methods fails in 40,000 scenes each (largest error of an intrinsic parameter 0.48).
- **The RANSAC tests that need a covariance try up to `10 * TIMES` scenes** (decided by the user), as 9 of their siblings
  already did. The Levenberg-Marquardt covariance fit fails with a `SingularMatrixException` in about half of the scenes
  (83 of 150 with the aspect ratio suggested, about 60 of 150 without suggestions, with any threshold), and the refiner
  then returns a `null` covariance by design. With 10 scenes, ten failures in a row happen in about 0.26% of the runs
  (scene seeds 1 to 10 with the aspect ratio suggested). The other four classes had no such failure in 200 repetitions.
- **MSAC is changed too**, although it had 0 failures in 100,000 scenes: same residual, same reasoning, same constant.
- **No production code changes.** Not the outlier generation either (the solution of #70): what is close to the threshold
  here is the wrong camera, not the outlier.
- **`INLIER_NOISE` becomes the literal `1e-6`** (the value it has today), because it is defined as the threshold divided
  by 10 and the seeded tests must keep their data.

Source: GitHub issue #167
Base branch: develop
Evidence: text; target: pr

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). The cause is described in the issue or PR, with the seed that reproduces it." | this plan (posted on the issue) and the PR description; regression test with scene seed 6520 | Task 1.3, Task 4.2 | text |
| 2 | "AC2 (R2, R3). The test, and any sibling with the same weakness, passes in at least 200 consecutive repetitions." | the five test classes run 200 times from a scratch harness (not committed) | Task 3 | text |
| 3 | "R2. ... Do not hide it by only loosening the tolerance without a reason." | manual: the diff changes no assertion tolerance; the only threshold changed gets stricter | Task 1, Task 2 | none |

## Current code state

- `src/test/java/com/irurueta/geometry/estimators/<M>DLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest.java`, with
  `<M>` = `LMedS` (constant `STOP_THRESHOLD`, line 61), `RANSAC` (`THRESHOLD`, 61), `MSAC` (69), `PROSAC` (61) and
  `PROMedS` (70). Each constant is `1e-5` and is used by the 28 `estimate_*` tests of its class. `INLIER_NOISE` is that
  constant divided by 10 and is only used by `estimate_whenSeeded_returnsSameResult`.
- `LinePlaneCorrespondencePinholeCameraRobustEstimator.singleBackprojectionResidual` (line 543) computes the residual, and
  `Plane.equals(Plane, double)` compares with the same expression.
- `LMedSRobustEstimator` (irurueta-numerical 1.9.0-SNAPSHOT) stops as soon as the threshold estimated from the median is not
  above the stop threshold.
- The flaky test creates its scene with unseeded randomizers, retries when the Euler angles are not valid, and ends at the
  first valid scene (`numValid`).

Failures measured in 100,000 seeded scenes per method, without refinement (maximum plane error above `1e-5`):

| Method | `1e-5` (current) | `1e-7` | `1e-9` |
|---|---|---|---|
| LMedS | 4 (seeds 6520, 37259, 81993, 94165) | 0 | 0 |
| RANSAC | 1 (94165) | 0 | 0 |
| MSAC | 0 | 0 | 0 |
| PROSAC | 1 (87082) | 0 | 0 |
| PROMedS | 1 (87082) | 1 (87082) | 0 |

With `1e-9` the maximum plane error of any scene is 1.2e-7 (the final value is `1e-12`: see "Choices made"). Scratch copies of the five classes with the new constants pass,
and the RANSAC class is not slower (10 to 11 s, 16 to 17 s before).

## Implementation steps

### Group 1 — Tests

Parallelizable: yes (different test classes)

- [x] **Task 1. Fix the LMedS test class and add the regression test** _(java)_ — regression test added in `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest` (55 tests pass; fails with `1e-5`, passes with `1e-9`). Coverage not applicable (test-only change), no Checkstyle issues (PMD and SpotBugs do not cover tests).
  - [x] Task 1.1. `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`: `STOP_THRESHOLD = 1e-9`, with a short
    comment: the residual is `1 - |cos(angle)|`, quadratic in the angle, so a loose threshold accepts a camera estimated
    from an outlier (#167). `INLIER_NOISE = 1e-6`.
  - [x] Task 1.2. Move the body of the loop of `estimate_whenResultNotRefined_returnsEstimatedPinholeCamera` to a `private`
    helper, without changing any assertion or tolerance. The test calls it with `new Random()` and a `null` seed:
    ```java
    /** Returns false if the Euler angles of the estimated camera are not valid and another scene must be tried. */
    private boolean checkEstimateNotRefined(final Random random, final Long seed) throws ...
    ```
    Both randomizers use the same `random` (`new UniformRandomizer(random)`,
    `new GaussianRandomizer(random, 0.0, STD_ERROR)`) and numbers are drawn in the current order; `seed` goes to
    `estimator.setSeed(seed)`. The seed below only reproduces the failure if this order is kept.
  - [x] Task 1.3. Add `estimate_whenSubsetWithOutlierHasSmallMedianResidual_returnsEstimatedPinholeCamera`: calls the helper
    with `new Random(6520L)` and seed `6520L` (a named constant) and asserts that it returns `true`. Check that it fails
    with `STOP_THRESHOLD = 1e-5` and passes with `1e-9` (restore `1e-9` afterwards).
- [x] **Task 2. Fix the sibling test classes** _(java)_ — constants changed in the RANSAC, MSAC, PROSAC and PROMedS test classes (all pass). Coverage not applicable (test-only change), no Checkstyle issues (PMD and SpotBugs do not cover tests).
  - [x] Task 2.1. `RANSACDLTLinePlane...Test`: `THRESHOLD = 1e-9` with the same comment, `INLIER_NOISE = 1e-6`.
  - [x] Task 2.2. `MSACDLTLinePlane...Test`: same.
  - [x] Task 2.3. `PROSACDLTLinePlane...Test`: same.
  - [x] Task 2.4. `PROMedSDLTLinePlane...Test`: same.
  - [x] Task 2.5. Added after the first run of Task 3: `1e-12` instead of `1e-9` in the five test classes, and the comment
    of the constant also mentions the slightly inaccurate camera.
  - [x] Task 2.6. Added after the first run of Task 3: in `RANSACDLTLinePlane...Test`, the 9 `estimate_*` tests that count
    covariances and looped over `TIMES` or `2 * TIMES` scenes now loop over `10 * TIMES`.

### Group 2 — Verification and changelog

Parallelizable: no — Task 5 checks the result of the other tasks

- [x] **Task 3. AC2: run the five test classes 200 times** _(java)_ — 200 repetitions per class, 0 failed tests.
  - [x] Task 3.1. From a harness outside the repository (scratchpad, JUnit launcher; not committed), run each class 200 times
    with 0 failures. Run it in the background, in parallel processes (at most 8), splitting the RANSAC class, whose
    refinement tests take 10 s or more per repetition, into several processes. Record the result here.
    - First run, with `1e-9` and the original number of scenes (ok/failed): LMedS 11000/0, MSAC 10800/0, PROSAC 11400/0,
      PROMedS 10999/1 (`estimate_whenValidDataWithoutRefinement_returnsExpectedEstimate`, focal length off by 1.1), RANSAC
      (4 x 50) 11199/1 (`estimate_whenAspectRatioIsSuggestedAndRefinementIsEnabled_returnsAccurateEstimate`, no covariance
      in 10 scenes). Both also fail with the previous `1e-5` (PROMedS 3 of 100,000 runs of the test, RANSAC 4 of 2,898).
      Causes and decisions: see "Choices made".
    - Final run, with `1e-12` and Task 2.6 (ok/failed): LMedS 11000/0, MSAC 10800/0, PROSAC 11400/0, PROMedS 11000/0,
      RANSAC (4 x 50) 11200/0.
- [x] **Task 4. Update the changelog** — `CHANGELOG.md` only (no tests, coverage or code-quality checks apply).
  - [x] Task 4.1. `CHANGELOG.md`, `[Unreleased]`, `### Fixed`: short entry for #167. `whats-new.adoc` needs no entry: nothing
    changes for the users of the library.
  - [x] Task 4.2. The PR description states the cause and scene seed 6520 (AC1). Text drafted in
    `/private/tmp/claude-501/s/837772618829/scratchpad/pr_note.md`; the caller adds it when opening the PR.
- [x] **Task 5. Run the whole build** _(java)_ — `mvn clean install` succeeds on the final tree: 10061 tests, 0 failures, 0 errors, 3 skipped; no Checkstyle, PMD, CPD, SpotBugs or Javadoc issue. No production code changed.
  - [x] Task 5.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc), delegated to `iru-gate-runner`.
  - [x] Task 5.2. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`. Leave the user's
    uncommitted changes in `.secrets.baseline` and `docs/package-lock.json` as they are and out of any commit.

## Out of scope

- `DEFAULT_STOP_THRESHOLD = 1.0` of the LMedS and PROMedS line/plane estimators. The residual is never above 1, so with the
  default value they stop at the first solution found, even if it comes from outliers. Measured with 20% of outliers: LMedS
  returns a wrong camera in 2,882 of 5,000 scenes without refinement and in 155 of 300 with it; PROMedS in none, because
  its quality scores put the inliers first. It is production behaviour, not the cause of this flaky test (which sets its
  own threshold), and it needs its own issue.
- Test classes of other estimators.
