# Implementation Plan

## Task summary

Issue #54 asks whether `UPnPPointCorrespondencePinholeCameraEstimator` can return the mirrored camera for planar 3D
points, as `EPnPPointCorrespondencePinholeCameraEstimator` did before #52. For planar points, a camera seeing the plane
from behind (`Pm`) gives the same projections as its reflection `Pt = -Pm * S`, so reprojection error alone cannot tell
them apart. EPnP now resolves this with `AbstractPnPPinholeCameraEstimator.pickBestPlanarSolution()`. UPnP still uses
`pickBestSolution()` (smallest reprojection error). Applying `pickBestPlanarSolution()` to UPnP as is made its tests fail
(e.g. `testEstimatePlanarZeroSkewnessZeroPrincipalPointNoSuggestion` 18/200 runs, `testEstimateGeneralZeroSkewnessZeroPrincipalPointNoSuggestion` 60/200 runs), because UPnP also estimates the focal length and the
sign of its camera has to be handled first.

Approach chosen (open to challenge at review): investigate first, fix only if the failure is reproduced.
1. Add a seeded regression test for UPnP, mirroring the EPnP one, to measure whether the mirrored camera is returned.
2. Diagnose, on the failing planar scenes, why the EPnP picker breaks UPnP (sign of the camera matrix / focal length,
   cheirality threshold on the reflected camera, general scenes wrongly routed through the planar picker).
3. If the mirrored camera is returned, adapt the planar selection for UPnP (focal length and camera sign aware),
   restrict it to `isPlanar` configurations, and keep general configurations on `pickBestSolution()`.
4. If it is never returned, keep the new test as a guard, document the finding in the Javadoc, and make no behavior
   change.

Source: GitHub issue #54
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Whether UPnP can also return the mirrored camera for planar configurations ... A seeded check like the EPnP regression test would tell." | Task 1 |
| 2 | "If it can, adapt the planar selection to UPnP: account for the estimated focal length and camera sign, then prefer the solution with the points in front of the camera." | Task 2, Task 3 |
| 3 | derived: if UPnP cannot return the mirrored camera, the finding is documented and no behavior changes | Task 2.3, Task 4 (n/a: mirror was reproduced) |
| 4 | derived: general (non-planar) UPnP estimation is unchanged and the previously failing tests (`...PlanarZeroSkewnessZeroPrincipalPointNoSuggestion`, `...GeneralZeroSkewnessZeroPrincipalPointNoSuggestion`) pass reliably over repeated runs | Task 3.3, Task 5 |
| 5 | derived: public API is unchanged and the robust UPnP estimators keep working | Task 3, Task 5 |
| 6 | derived: quality gates (Checkstyle, PMD, CPD, SpotBugs) and coverage stay green | Task 5 |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI. Docs: Antora under `docs/`
  (`docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`).
- `src/main/java/com/irurueta/geometry/estimators/AbstractPnPPinholeCameraEstimator.java`
  - `pickBestSolution()` (line ~396): smallest reprojection error.
  - `pickBestPlanarSolution()` (line ~420): for each solution, if most points are not in front
    (`areMostPointsInFront`), builds the reflected solution `-P * S` (`planeReflection()`, `reflectedSolution()`), which
    is decomposed with `camera.decompose()`, and prefers solutions with most points in front, then smallest error.
  - `Solution` (line ~979) holds `camera` and `reprojectionError`.
- `src/main/java/com/irurueta/geometry/estimators/EPnPPointCorrespondencePinholeCameraEstimator.java` line ~326:
  `isPlanar ? pickBestPlanarSolution() : pickBestSolution()`.
- `src/main/java/com/irurueta/geometry/estimators/UPnPPointCorrespondencePinholeCameraEstimator.java`
  - `estimate()` (line ~278-315): `generalSolution1()`, `generalSolution2()` (returns immediately when `isPlanar`),
    then `pickBestSolution()` at line ~304.
  - `computePossibleSolutionWithPoseAndReprojectionError(controlCameraPoints, focalLength)` (line ~975): focal length
    `f = sqrt(|a[i]/a[j]|)` is always positive, intrinsics built with that `f`, pose from
    `worldToCameraTransformationMetric()`; camera center `C = -R' t / s`.
  - Candidates come from beta sign variants of the nullspace vectors.
- Tests: `src/test/java/com/irurueta/geometry/estimators/UPnPPointCorrespondencePinholeCameraEstimatorTest.java`
  (planar and general tests, no seeded cheirality check); EPnP's
  `testEstimatePlanarReturnsSolutionInFrontOfCamera` (`PLANAR_REGRESSION_SEED = 42`, `PLANAR_REGRESSION_TIMES = 50`,
  `PLANAR_REGRESSION_POINTS = 20`, `PLANAR_REGRESSION_CENTER_ERROR = 1e-3`) is the template.
- Precedent: `.archive/implementation_plan_53.md` (planar detection in the same abstract class) and commit `e6f8cd4e`
  (#52).
- Conventions (CLAUDE.md): no `m` prefix, members ordered public to private, no `volatile`, keep public API, keep
  the `| RuntimeException` fallbacks and `locked` reset in `finally`, reuse irurueta dependencies before writing new
  algorithms.

## Implementation steps

### Group 1 — Investigation (Parallelizable: yes, one task)

- [x] Task 1. Seeded regression test measuring the mirrored camera in UPnP _(java)_
  - [x] Task 1.1. In `UPnPPointCorrespondencePinholeCameraEstimatorTest.java` add
    `testEstimatePlanarReturnsSolutionInFrontOfCamera` following the EPnP test: seeded `Random`, random planar scenes
    (plane at random orientation and distance, points in front of a random camera), estimate with the default UPnP
    estimator, and assert the camera center is within `1e-3` of the true one and the points are in front of the camera.
    Count scenes where the center is the mirror image across the plane.
  - [x] Task 1.2. Run it (delegate to `iru-gate-runner` with `iru-java-test` and the selector
    `UPnPPointCorrespondencePinholeCameraEstimatorTest#testEstimatePlanarReturnsSolutionInFrontOfCamera`) and record
    the number of mirrored results in the Javadoc/commit notes. This result decides whether Groups 2 and 3 change
    behavior.
    Result (seed 42, 50 planar scenes, plane slanted 45 degrees because a fronto-parallel plane cannot give the focal
    length): 14 mirrored cameras, 20 other wrong cameras (neither true nor mirrored), 16 correct. The test fails as
    expected and is kept as-is; the mirrored camera IS returned, so Groups 2 and 3 must change behavior. Test-only
    change in `UPnPPointCorrespondencePinholeCameraEstimatorTest.java`; no main code touched, Checkstyle/PMD/CPD/SpotBugs
    (`mvn verify -DskipTests`) clean.

### Group 2 — Diagnosis and decision (Parallelizable: no — depends on Task 1's measurement)

- [x] Task 2. Diagnose the failures of the EPnP picker on UPnP _(java)_
  - [x] Task 2.1. Temporarily route UPnP through `pickBestPlanarSolution()` when `isPlanar` and print, for the failing
    seeded scenes of the two tests named in the issue, each candidate's focal length, sign of the camera matrix
    determinant, `areMostPointsInFront` result, reprojection error and whether the reflected camera was chosen.
    Do not commit this instrumentation.
    Done with throwaway instrumentation (a debug picker in `AbstractPnPPinholeCameraEstimator`, hooks in
    `UPnPPointCorrespondencePinholeCameraEstimator.estimate()`, two temporary test classes); fully reverted
    (`git diff -- src/main` is empty, temporary tests deleted, `target/` debug classes removed).
  - [x] Task 2.2. Identify the cause (candidate: `reflectedSolution()` yields a camera whose decomposition has negative
    focal length or flipped rotation handedness; or the picker runs for `isGeneral` solutions too; or the true camera
    has `isPointInFrontOfCamera` false because of the sign of `-P`).
    Findings (all measured):
    - Not the focal length or the camera sign: every candidate and every reflected candidate has the true focal
      length (positive) and a positive determinant of the camera matrix, so `reflectedSolution()` is sound.
    - The 20 "other wrong" scenes of the seeded test are NOT picker failures: the true camera is never generated.
      Planar UPnP produces only 2 candidates (beta sign of the single null-space vector). Their control points in
      camera coordinates are exact (true, and negated), but the pose computed from them by
      `MetricTransformation3DEstimator` is garbage in about 40% of the scenes (reprojection error in the hundreds,
      centers 40-150 away from both the true and the mirrored center). With the picker routed, seeded results are
      0 mirrored, 30 correct, 20 wrong (true camera not among candidates nor reflections).
    - Root cause of those 20: bug in `MetricTransformation3DEstimator.estimate()` (and the same code pattern in
      `MetricTransformation2DEstimator`). With 3 coplanar control points the cross-covariance matrix has rank 2, so
      the third singular vectors are arbitrary and `det(V*U^T)` is negative about half of the time. The code then
      fixes the reflection by negating the third COLUMN OF R, but the correct fix is `R = V*diag(1,1,-1)*U^T`, i.e.
      negating the third column of V (the code's own comment says "R = V*e*U^T", and the two are only equal when U is
      the identity). The result is an orthogonal matrix with det +1 that is not the least-squares rotation. For full
      rank (non coplanar) point sets `det < 0` practically never happens, which is why it went unnoticed. EPnP planar
      uses the same estimator, so it benefits from the fix as well.
    - Experiment (reverted): negating the third column of V instead of R makes the seeded test pass with the EPnP
      picker (50/50 scenes correct, 0 mirrored); `MetricTransformation3D*`, `EuclideanTransformation*` and
      `EPnP*` tests still pass (218 tests). The fix alone, without the picker, is not enough: both candidates become
      exact (true and mirrored, equal reprojection error), so `pickBestSolution()` would pick between them at random.
    - The two tests named in the issue (`testEstimatePlanarZeroSkewnessZeroPrincipalPointNoSuggestion`,
      `testEstimateGeneralZeroSkewnessZeroPrincipalPointNoSuggestion`) fail with the picker because of their scene
      generator, not because of the picker on planar scenes: camera center and 3D points are drawn independently in
      [50, 100]^3, so in most scenes the TRUE camera has most points BEHIND it (planar: 188 of 200 scenes; general:
      126 of 200). In those scenes the in-front camera is the mirrored one, and the picker (correctly, by cheirality)
      returns it, so the ground truth comparison fails; all 188 planar failures matched the mirrored center to 1e-9.
    - The picker must not run for general configurations: when forced for general scenes (200 scenes) it fails in
      124 (63 with a wrong focal length), all in scenes where the true camera has points behind it. For 4 control
      points `planeReflection()` still builds a bogus "plane" from the first two control points and the centroid,
      and the bogus reflected camera replaces the right one.
  - [x] Task 2.3. Write down the decision in the Task 3 notes: fix needed (Task 3) or not (Task 4 only).
    Decision: fix needed (Task 3). The mirror is reproduced (14 of 50) so Task 3 is required and Task 4 is not
    applicable. See the notes under Task 3.

### Group 3 — UPnP planar selection fix, only if Task 1 reproduces the mirror (Parallelizable: no — Task 3.2 uses the helper from Task 3.1)

- [x] Task 3. Adapt the planar selection to UPnP _(java)_
  - Decision from Task 2: fix needed; Task 4 is not applicable. Proposed design (revises Task 3.1, because the
    focal length and the camera sign are NOT the problem; two real defects and one test-data defect were found):
    1. Fix the reflection handling in `MetricTransformation3DEstimator.estimate()` (and, same bug, in
       `MetricTransformation2DEstimator.estimate()`): when `det(R) < 0`, negate the third column of V and recompute
       `R = V*U^T` (use `v.multiply(u.transposeAndReturnNew(), r)`) instead of negating the third column of R.
       Add a unit test with 3 coplanar points and a known proper rotation, repeated over several seeded rotations
       so both signs of `det(V*U^T)` occur, asserting that rotation, scale and translation are recovered.
    2. In `UPnPPointCorrespondencePinholeCameraEstimator.estimate()` use
       `isPlanar ? pickBestPlanarSolution() : pickBestSolution()` (same as EPnP). General configurations must keep
       `pickBestSolution()`. No change to `pickBestPlanarSolution()` itself is needed for UPnP (focal length and
       determinant sign are already positive for every candidate and reflected candidate).
    3. Fix the generators of the two issue tests (and any other UPnP planar test comparing against ground truth) so
       the points are in front of the true camera (as the new seeded test does, asserting
       `camera.isPointInFrontOfCamera` for every point), otherwise the expected result is the mirrored camera.
       The general test stays on `pickBestSolution()` and needs no generator change.
  - Verification target: the seeded test reports 0 mirrored and 0 failed of 50; the two issue tests never fail over
    200 repetitions.
  - [x] Task 3.1. Fix the reflection handling in `MetricTransformation3DEstimator` (and `MetricTransformation2DEstimator`)
    as described in the design above, with a unit test using coplanar points. (Replaces the original focal length / camera
    sign normalization idea, which Task 2 showed to be unnecessary.)
  - [x] Task 3.2. In `UPnPPointCorrespondencePinholeCameraEstimator.estimate()` use
    `isPlanar ? pickBestPlanarSolution() : pickBestSolution()` (same as EPnP), updating the class Javadoc.
  - [x] Task 3.3. Add `UPnPPointCorrespondencePinholeCameraEstimatorTest` cases: the seeded test from Task 1 now asserts
    zero mirrored results, plus a planar test with the plane behind a mirrored initial guess. Run the two issue tests
    200 times (loop in a throwaway script, not committed) and confirm they never fail.
  - [x] Task 3.4. Check the robust UPnP estimators (`RANSAC/LMedS/MSAC/PROSAC/PROMedS UPnP…`) tests still pass; add a
    short seeded planar check to one of them if cheap, as done in #52.
    Done. 3.1: det(R)<0 now negates the third (2D: second) column of V and recomputes R = V*U^T in
    `MetricTransformation3DEstimator`/`MetricTransformation2DEstimator`; seeded tests
    `testEstimateCoplanarPointsOverSeededRotations` / `testEstimateTwoPointsOverSeededRotations` (fail with the old code,
    pass now). 3.2: `UPnPPointCorrespondencePinholeCameraEstimator.estimate()` uses
    `isPlanar ? pickBestPlanarSolution() : pickBestSolution()`, class Javadoc updated. 3.3: seeded UPnP test now 0
    mirrored / 0 failed of 50; scene generators of `testEstimatePlanarNoSuggestion` and
    `testEstimatePlanarZeroSkewnessZeroPrincipalPointNoSuggestion` now put points around the centroid in front of the
    true camera (scene skipped otherwise). Throwaway loop (not committed): both issue tests, the planar test and the
    seeded test 0 failures in 200 runs each. The optional "plane behind a mirrored initial guess" test was not added
    (not needed, the seeded test covers the mirrored result). 3.4: all robust UPnP tests pass in the full suite (4141
    tests, 0 failures); the optional extra seeded planar robust check was not added. Quality: `mvn verify -DskipTests`
    Checkstyle 0 violations, PMD/CPD/SpotBugs green.

### Group 4 — No-fix path, only if Task 1 never reproduces the mirror (Parallelizable: yes, one task)

- [x] Task 4. (NOT APPLICABLE: mirror reproduced, fix applied in Task 3) Document why UPnP is not affected _(java)_
  - Not applicable: Task 2 reproduced the mirror (see Task 3 notes); skip this group.
  - [x] Task 4.1. Add to the `UPnPPointCorrespondencePinholeCameraEstimator` class Javadoc a short note explaining why
    the mirrored camera cannot be returned (the finding from Task 2), and keep the Task 1 test as a guard.

### Group 5 — Docs and validation (Parallelizable: no — validates the final code)

- [x] Task 5. Docs, changelog and final gates
  - [x] Task 5.1. Update `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc` (UPnP planar behavior), `whats-new.adoc`
    and `CHANGELOG.md` (run `/iru-update-docs`); say "fixed" or "verified not affected" depending on the outcome.
  - [x] Task 5.2. Run the full build with quality gates (`mvn clean install`) via `iru-gate-runner`; confirm coverage and
    Checkstyle/PMD/CPD/SpotBugs are green; then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 5.3. Report to the user any missing or limited dependency features found (none expected: no new
    algebra or polynomial code is planned).
