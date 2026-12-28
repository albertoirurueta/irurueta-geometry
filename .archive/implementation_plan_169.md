# Implementation Plan

## Task summary

`LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator` and
`PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator` have `DEFAULT_STOP_THRESHOLD = 1.0`, but the residual of a
line/plane correspondence, `1 - |cos(angle)|`, is never above 1. With the default value the search always ends at the
first camera found, even if it was estimated from outliers.

Choices made:

- **`DEFAULT_STOP_THRESHOLD = 1e-9` in both classes** (decided by the user from the measurements below). The residual is
  about `angle^2 / 2`, so 1e-9 is an angle of about 4.5e-5 radians.
- **Known cost, accepted:** in PROMedS the stop threshold is also the inlier threshold, and the smaller of the two sets of
  inliers is kept. With noise of about 1e-4 or more in the parameters of the unit-norm planes, PROMedS does all its
  2,876 iterations (about 0.2 s per estimation) and reports very few inliers. Users with such data should set a larger
  stop threshold; this is documented.
- **Only the constant and its documentation change**, not the algorithm, signatures or visibility.
- **The 1.0 of the point correspondence estimators is not touched**: their residual is in pixels.

Source: GitHub issue #169
Base branch: develop
Evidence: text; target: pr

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). With the default stop threshold and 20% of outliers, LMedS returns the correct camera in a seeded test that fails with `1.0`." | seeded unit test in the LMedS test class, checked to fail with `1.0` | Task 1.3, Task 1.4 | text |
| 2 | "AC2 (R2). The chosen value and its measurements, with and without noise, are in the issue or PR." | manual: the "Measurements" section below is posted on the issue with this plan | Task 4.2 | text |
| 3 | "AC3 (R1). `CHANGELOG.md` notes the behaviour change (the value of a public constant changes)." | manual: entry in `CHANGELOG.md` | Task 3.1 | none |
| 4 | "R3. Document in the Javadoc the range of the residual and what the threshold means." | Javadoc build without warnings | Task 1.2, Task 2.2 | none |

## Current code state

- `src/main/java/com/irurueta/geometry/estimators/<M>DLTLinePlaneCorrespondencePinholeCameraRobustEstimator.java`, with
  `<M>` = `LMedS` (constant at line 51) and `PROMedS` (line 49). The constant initializes the private field
  `stopThreshold` in every constructor. The Javadoc of the constant, the field, `getStopThreshold` and
  `setStopThreshold` is a generic text that does not mention the residual.
- The value is used in three places: the stop condition of the inner `irurueta-numerical` estimator; in PROMedS also the
  inlier threshold (`RobustListener.getThreshold()`, with `useInlierThresholds` and `stopThresholdEnabled` true by
  default); and `getRefinementStandardDeviation()`, which returns `max(estimated threshold, stopThreshold)`.
- `LinePlaneCorrespondencePinholeCameraRobustEstimator.singleBackprojectionResidual` (line 548) computes the residual,
  which since #172 ignores the norm and sign of the plane.
- RANSAC, MSAC and PROSAC use `DEFAULT_THRESHOLD = 1e-6` for the same residual.
- Tests: `<M>DLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`. `constants_whenDefined_haveExpectedValues`
  expects `1.0` (line 115 in LMedS, 152 in PROMedS). All the `estimate_*` tests set their own `STOP_THRESHOLD = 1e-12`.
  The LMedS class has the helper `checkEstimateNotRefined(Random, Long)` (line 4810).
- Docs: `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`, line 526 (row "DLT line/plane"), only gives
  `DEFAULT_THRESHOLD = 1e-6`.

### Measurements

Seeded scenes like those of the unit tests (500 to 1000 correspondences, 20% of outliers), scene seed = estimator seed.
The noise is Gaussian, with standard deviation `s`, added to the four parameters of the unit-norm inlier planes. A camera
is wrong if any back-projected plane is more than `4.5e-3 + 30 s` radians from the true one (with `s = 0`, a residual of
`1e-5`, the criterion of the issue). The noise limit is only a reference to compare thresholds: a camera from a minimal
subset of 4 noisy samples is not accurate, so many cameras are above it with any threshold.

Exact inliers, without refinement, 100,000 scenes, wrong cameras (PROMedS with random quality scores, its worst case):

| Method | `1e-5` | `1e-6` | `1e-7` | `1e-9` |
|---|---|---|---|---|
| LMedS | 4 | 0 | 0 | 0 |
| PROMedS | 15 | 1 | 1 | 0 |

With `1.0`: LMedS 259 of 500, PROMedS 0 of 500 with good scores and 291 of 500 with random ones.

With noise, without refinement (PROMedS with good scores), wrong cameras / mean iterations; 500 scenes, except LMedS with
`1e-7` and `1e-6`, which are 1,000:

| Method | `s` | `1.0` | `1e-5` | `1e-6` | `1e-7` | `1e-9` |
|---|---|---|---|---|---|---|
| LMedS | 1e-7 | - | 377 / 2.5 | 338 / 2.7 | 252 / 3.3 | 16 / 8.0 |
| LMedS | 1e-6 | - | 725 / 3.3 | 646 / 4.6 | 470 / 8.0 | 80 / 31.9 |
| LMedS | 1e-5 | 487 / 1 | 453 / 7.4 | 406 / 14.3 | 314 / 30.3 | 234 / 67.8 |
| LMedS | 1e-4 | 498 / 1 | 466 / 30.4 | 441 / 52.7 | 433 / 67.7 | 432 / 71.7 |
| LMedS | 1e-3 | 498 / 1 | 470 / 67.3 | 469 / 71.7 | 469 / 71.7 | 469 / 71.7 |
| PROMedS | 1e-7 | - | 206 / 1.1 | 191 / 1.2 | 146 / 1.6 | 12 / 6.9 |
| PROMedS | 1e-6 | - | 386 / 1.6 | 356 / 2.6 | 259 / 6.7 | 15 / 44.4 |
| PROMedS | 1e-5 | 478 / 1 | 455 / 7.2 | 417 / 16.3 | 293 / 43.0 | 14 / 653.9 |
| PROMedS | 1e-4 | 497 / 1 | 468 / 43.8 | 389 / 144.2 | 197 / 675.0 | 97 / 2876 |
| PROMedS | 1e-3 | 500 / 1 | 363 / 526.8 | 231 / 2876 | 229 / 2876 | 229 / 2876 |

- LMedS never needs more than 74 iterations (about 4 ms).
- Inliers reported by PROMedS, as a fraction of the true ones, with `1e-6`, `1e-7` and `1e-9`: 0.62, 0.62 and 0.61 with
  `s = 1e-5`; 0.62, 0.61 and 0.015 with `s = 1e-4`; 0.20, 0.015 and 0.005 with `s = 1e-3`.
- With refinement and covariance (40 scenes per case, good scores), wrong cameras with `1.0` and `1e-9`: LMedS 21 and 0
  with exact inliers, 40 and 33 with `s = 1e-4`, 40 and 37 with `s = 1e-3`; PROMedS 0 and 0, 40 and 10, 40 and 19. The
  covariance was available in all the cases with `1e-9` except 2 of 40 (PROMedS, `s = 1e-4`). So the smaller minimum
  standard deviation does no harm, and refinement does not repair a wrong camera.

## Implementation steps

### Group 1 — New default value, Javadoc and tests

Parallelizable: yes (each task edits its own class and its own test class)

- [x] **Task 1. LMedS estimator** _(java)_ — implemented in `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator`
  and its test class.
  Validation: 89.1% line, 87.5% branch coverage; full suite 10071 tests, 0 failures, 0 errors, 3 skipped; no Checkstyle (main and
  test), PMD, CPD or SpotBugs issues; Javadoc with `-Dshow=private` without warnings; license headers compliant.
  - [x] Task 1.1. `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator`: `DEFAULT_STOP_THRESHOLD = 1e-9`.
  - [x] Task 1.2. Javadoc of the constant, the field, `getStopThreshold` and `setStopThreshold`: the value is compared with
    the median of the residuals; the residual is `1 - |cos(angle)|` between the back-projected line and the plane, from 0
    (equal planes) to 1 (orthogonal ones), about `angle^2 / 2` for small angles (1e-9 is about 4.5e-5 radians); a value of
    1 or more always accepts the first camera found, even if it comes from outliers; it is also the minimum standard
    deviation used in the refinement. Keep the full text in the constant and short references in the other three.
  - [x] Task 1.3. `LMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`: expect `1e-9` in
    `constants_whenDefined_haveExpectedValues`, and add
    `estimate_whenDefaultStopThresholdAndOutliers_returnsEstimatedPinholeCamera`: seeds 1 to `TIMES` (scene seed =
    estimator seed), without refinement and without calling `setStopThreshold`. Reuse `checkEstimateNotRefined` by giving
    it a parameter for the stop threshold, keeping the order in which random numbers are drawn (the test of seed 6520
    depends on it), and change no tolerance.
  - [x] Task 1.4. Check that the new test fails with `1.0` and restore `1e-9`. Record the result here.
    Result: with `1.0` the new test fails at seed 5 (seeds 1 to 4 pass) with
    `org.opentest4j.AssertionFailedError: expected: <true> but was: <false>`, from the check of the back-projected planes
    in `checkEstimateNotRefined`. `1e-9` is restored, and the 56 tests of the class pass with it.
- [x] **Task 2. PROMedS estimator** _(java)_ — implemented in `PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator`
  and its test class.
  Validation: 93.3% line, 90.9% branch coverage; full suite 10071 tests, 0 failures, 0 errors, 3 skipped; no Checkstyle (main and
  test), PMD, CPD or SpotBugs issues; Javadoc with `-Dshow=private` without warnings; license headers compliant.
  - [x] Task 2.1. `PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimator`: `DEFAULT_STOP_THRESHOLD = 1e-9`.
  - [x] Task 2.2. Same Javadoc as Task 1.2, and also: the value is the inlier threshold too, so with noisy data (about 1e-4
    or more in the parameters of the unit-norm planes) the default makes the estimator do all its iterations and report
    very few inliers, and a larger value should be set.
  - [x] Task 2.3. `PROMedSDLTLinePlaneCorrespondencePinholeCameraRobustEstimatorTest`: expect `1e-9` in
    `constants_whenDefined_haveExpectedValues`, and add
    `estimate_whenDefaultStopThresholdAndRandomQualityScores_returnsExpectedEstimate`: seeds 1 to `TIMES`, exact inliers,
    20% of outliers, quality scores drawn at random (they do not tell inliers from outliers), without refinement and
    without calling `setStopThreshold`; every back-projected plane equals the true one with `ABSOLUTE_ERROR`.
  - [x] Task 2.4. Check that the new test fails with `1.0` and restore `1e-9`. Record the result here.
    Result: with `1.0` the new test fails at seed 1 with
    `org.opentest4j.AssertionFailedError: seed 1 ==> expected: <true> but was: <false>`, from the check of the
    back-projected planes. `1e-9` is restored, and the 56 tests of the class pass with it.

### Group 2 — Documentation and full build

Parallelizable: no — Task 4 checks the result of the other tasks

- [x] **Task 3. Documentation** — run `/iru-update-docs` limited to these pages, or edit them directly. Done by editing
  `CHANGELOG.md`, `pinhole-camera-estimators.adoc` and `whats-new.adoc` directly (documentation only: no tests,
  coverage or code analysis apply; docs site not built).
  - [x] Task 3.1. `CHANGELOG.md`, `[Unreleased]`, `### Fixed`: short entry marked **Behavior change** for #169: old and new
    value, why, and that PROMedS users with noisy planes should set a larger stop threshold.
  - [x] Task 3.2. `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`, row "DLT line/plane": add
    `DEFAULT_STOP_THRESHOLD = 1e-9` for LMedS and PROMedS, and that in PROMedS it is also the inlier threshold.
  - [x] Task 3.3. `docs/modules/ROOT/pages/whats-new.adoc`, `== Unreleased`: matching entry linking to #169.
- [x] **Task 4. Whole build** _(java)_
  - [x] Task 4.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc), delegated to `iru-gate-runner`.
  - [x] Task 4.2. Keep the "Measurements" section in this plan: it is posted on the issue (AC2).
  - [x] Task 4.3. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`. Leave the user's
    uncommitted changes in `.secrets.baseline` and `docs/package-lock.json` as they are and out of any commit.

  - Result: `mvn clean install` succeeded with 10071 tests, 0 failures, 0 errors and 3 skipped; no Checkstyle, PMD,
    CPD, SpotBugs or Javadoc issues. `build-info.properties` restored.

## Out of scope

- The `1.0` default of the LMedS and PROMedS point correspondence estimators (residual in pixels).
- Separating the inlier threshold from the stop threshold in the PROMedS estimators, or refitting the camera with all the
  inliers.
