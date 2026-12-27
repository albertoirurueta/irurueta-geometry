# Implementation Plan

## Task summary

Issue #166: the robust PnP estimators choose the best camera by reprojection distance only. A projection does not tell
whether a point is in front of or behind the camera, so a camera with every 3D point behind it can win (observed with
`EPnPPointCorrespondencePinholeCameraRobustEstimator`, 0 of 55 points in front). A robust estimator must not return such
a camera when another candidate has the points in front (R1), and UPnP and DLT must be checked too (R2).

Findings of a throwaway prototype (55 points, 20 % outliers, 0.5 px of noise, noisy 3D points, threshold 10 px,
200 scenes per method), number of returned cameras with most points behind:

| Estimator | RANSAC | LMedS | MSAC | PROSAC | PROMedS | With both checks below |
|---|---|---|---|---|---|---|
| EPnP | 10 | 4 | 82 | 14 | 1 | 0 |
| UPnP | 16 | 10 | 91 | 18 | 3 | 0 |
| DLT | 32 | 32 | 93 | 32 | 18 | 0 |

So R2 is answered: **UPnP and DLT need the same fix**. Approach, applied to the three point-based families:

1. The residual of a correspondence whose 3D point is behind the candidate is `Double.POSITIVE_INFINITY`, so it is never
   an inlier (this is what Algorithm 2.1 of the thesis does).
2. A candidate having more than half of all the 3D points behind is discarded. This is needed besides 1 because MSAC
   replaces residuals above the threshold by the threshold and minimizes their median: when the median saturates, the
   first candidate wins, whatever side the points are on (with 1 alone, MSAC still returned 16, 22 and 19 bad cameras of 40).
3. The check is a setting, **enabled by default, that can be disabled** (decided by the user). Reason: when the y axis of
   the images points up, the correct camera (positive focal lengths, proper rotation) has all the points behind it. That
   works today, and with the check it silently gives wrong poses (EPnP RANSAC median center error 0.22 -> 20.1).

Points at infinity (`w = 0`) have no side, so they are not considered to be behind.

Out of scope: the line/plane DLT estimator (it has no 3D points) and the non-robust estimators.

Source: GitHub issue #166
Base branch: develop
Evidence: text; target: pr
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "R1. A robust PnP estimator does not return a camera with most of its inlier points behind it when another candidate has them in front." | unit test `PointCorrespondencePinholeCameraRobustEstimatorCheiralityTest` (EPnP and UPnP, 5 methods each) | Task 1, Task 6, Task 7 | text |
| 2 | "R2. Check whether UPnP and DLT need the same." | measured (table above); same unit test for UPnP and DLT | Task 6, Task 7 | text |
| 3 | derived: the check is enabled by default, can be disabled, cannot be changed while locked, and when disabled the results for y-up images are the same as before | unit test `PointCorrespondencePinholeCameraRobustEstimatorCheiralityTest` | Task 5, Task 7 | text |
| 4 | derived: the points provided by the caller are not modified by the check | unit test `CameraSideCheckerTest` | Task 1 | text |
| 5 | derived: the existing robust camera tests pass with the check enabled, without becoming slower | unit tests `*PointCorrespondencePinholeCameraRobustEstimatorTest` | Task 2, Task 3, Task 4, Task 9 | text |
| 6 | derived: the new setting and the behavior change are documented | `/iru-update-docs` | Task 8 | none |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI, Antora docs under `docs/`. All paths below are relative to
  `src/main/java/com/irurueta/geometry/estimators/` or `src/test/java/com/irurueta/geometry/estimators/`.
- `PointCorrespondencePinholeCameraRobustEstimator` (abstract, extends `PinholeCameraRobustEstimator`): holds
  `protected List<Point3D> points3D`, `protected List<Point2D> points2D` and the setting
  `normalizeSubsetPointCorrespondences` with its default constant, getter and setter (throws `LockedException`): the
  template for the new setting. `attemptRefine` refines the winner using its inliers.
- `EPnP…`, `UPnP…` and `DLTPointCorrespondencePinholeCameraRobustEstimator` have each an inner class `RobustListener`
  shared by their RANSAC, LMedS, MSAC, PROSAC and PROMedS subclasses, with the same two methods to be changed:
  `estimatePreliminarSolutions` (adds the camera of the non-robust estimator to `solutions`) and `computeResidual`
  (`currentEstimation.project(point3D, testPoint)` and `testPoint.distanceTo(point2D)`).
- `PinholeCamera.isPointInFrontOfCamera(Point3D)` exists, but `getCheirality` normalizes the point it receives (it modifies
  the caller's points) and computes a determinant on each call. `getInternalMatrix()` returns a copy and
  `getCameraSign()` the sign of the camera. `AbstractPnPPinholeCameraEstimator.areMostPointsInFront` (private, used only
  for planar scenes) copies each point for that reason.
- irurueta-numerical 1.9.0-SNAPSHOT: RANSAC, PROSAC, LMedS and PROMedS accept infinite residuals (`Infinity < threshold` is
  false; an infinite median never improves the best one, and `RobustEstimatorException` is thrown if there is no solution).
- Tests: in most scenes of the general (non-planar) tests of these estimators, the camera center and the points are drawn
  independently in `[50, 100]^3`, so often **the true camera has its points behind it**. With the check enabled those scenes
  have no right solution: tests fail or spend all the iterations. Planar tests already place the points in front.
- Precedent: `.archive/implementation_plan_54.md` (mirrored camera of planar UPnP, same correction of test scenes).
- Conventions (CLAUDE.md): no `m` prefix, members ordered public to private, `final var`, no `volatile`, test names
  `method_whenCondition_expectedResult`, package-private `@Test` methods, public API preserved, `locked` reset in `finally`.

## Implementation steps

### Group 1 — Side of the points (Parallelizable: yes, one task)

- [x] Task 1. Add the package-private helper `CameraSideChecker` _(java)_ — `CameraSideChecker.java`; tests in CameraSideCheckerTest (11 passed; 100% line and branch coverage), no Checkstyle/PMD/CPD/SpotBugs issues. Full suite not run at this stage.
  - [x] Task 1.1. Create `CameraSideChecker.java`: `final class` telling which points are behind a camera, without modifying
    the camera nor the points, and computing the sign of each camera only once. Sketch:
    ```java
    void setCamera(final PinholeCamera camera) throws CameraException {
        // third row of the camera matrix, with the sign of the camera fixed
        final var sign = camera.getCameraSign();
        final var matrix = camera.getInternalMatrix();
        for (var i = 0; i < row.length; i++) { row[i] = sign * matrix.getElementAt(2, i); }
    }
    boolean isBehind(final Point3D point) {
        final var w = point.getHomW();
        return w * (row[0] * point.getHomX() + row[1] * point.getHomY() + row[2] * point.getHomZ() + row[3] * w) < 0.0;
    }
    boolean areMostBehind(final List<Point3D> points)   // 2 * behind > points.size()
    ```
    Class Javadoc: not thread-safe; points at infinity are never behind; why `isPointInFrontOfCamera` is not used
    (it modifies the point and computes a determinant per call).
  - [x] Task 1.2. Add `CameraSideCheckerTest`: agrees with `PinholeCamera.isPointInFrontOfCamera` for random points on both
    sides (inhomogeneous and homogeneous, also with negative `w`); same answer when the camera matrix is multiplied by -1;
    point at infinity is not behind; `areMostBehind` with more than, exactly and less than half of them; the camera
    matrix and the homogeneous coordinates of the points are not modified.

### Group 2 — Physically valid test scenes (Parallelizable: yes, each task edits different files)

These changes only touch tests and must pass with the current main code, before the check is added.
When a drawn point is behind the true camera, replace it by its reflection through the camera center, `2 * C - X`, which is in
front and has exactly the same projection, so nothing else of the scene changes. Leave planar scenes as they are.

- [x] Task 2. Points in front of the true camera in the EPnP robust tests _(java)_ — tests only; 5 classes, 264 tests passed (same counts and names as before), 10 point loops per class; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. In `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}EPnPPointCorrespondencePinholeCameraRobustEstimatorTest`, add a
    `private static` helper `inFrontOf(camera, cameraCenter, point)` and use it for each point of every general scene,
    `estimate_whenSeeded_returnsSameResult` included.
  - [x] Task 2.2. Run the five classes at the same time, via `iru-gate-runner` with `iru-java-test`.
- [x] Task 3. Same change in the UPnP robust tests _(java)_ — tests only; 5 classes, 236 tests passed (unchanged), 10 point loops per class; no new quality issues.
  - [x] Task 3.1. In the five `*UPnPPointCorrespondencePinholeCameraRobustEstimatorTest` classes, as in Task 2.1.
  - [x] Task 3.2. Run the five classes, as in Task 2.2.
- [x] Task 4. Same change in the DLT robust tests _(java)_ — tests only; 5 classes, 281 tests passed (unchanged), 28 point loops per class (every drawn point was behind and is reflected); no new quality issues.
  - [x] Task 4.1. In the five `*DLTPointCorrespondencePinholeCameraRobustEstimatorTest` classes, as in Task 2.1.
  - [x] Task 4.2. Run the five classes, as in Task 2.2.

### Group 3 — Check in the robust estimators (Parallelizable: no — Task 6 uses the setting of Task 5, and Task 7 tests both)

- [x] Task 5. Add the setting to `PointCorrespondencePinholeCameraRobustEstimator` _(java)_
  Done: `PointCorrespondencePinholeCameraRobustEstimator` (and `CameraSideChecker.setCameraIfChanged`, with 2 new tests in
  CameraSideCheckerTest, 13 passed, 100% line and branch coverage). Base class 199/215 lines, 42/50 branches.
  No new Checkstyle/PMD/CPD/SpotBugs issues (one PMD reference comparison is intended and suppressed).
  - [x] Task 5.1. Add `public static final boolean DEFAULT_CHEIRALITY_CHECKED = true`, `protected boolean cheiralityChecked =
    DEFAULT_CHEIRALITY_CHECKED`, `isCheiralityChecked()` and `setCheiralityChecked(boolean) throws LockedException`. Javadoc: what is
    rejected, the residuals of points behind are infinite, points at infinity are accepted, and when to disable it (images
    whose y axis points up, whose correct camera has the points behind it).
  - [x] Task 5.2. Add package-private methods shared by the three listeners, so the logic is written once:
    `boolean isValidSolution(PinholeCamera, CameraSideChecker)` (true if the check is disabled; otherwise false if most of
    `points3D` are behind or `CameraException` is thrown) and `double reprojectionResidual(PinholeCamera, int, Point2D testPoint,
    CameraSideChecker)` (infinite if the check is enabled and the point is behind; otherwise the current distance).
- [x] Task 6. Use them in the three `RobustListener` classes _(java)_
  Done: EPnP (167/168 lines), UPnP (105/106) and DLT (64/64) estimators, listeners 43/46 lines, 100% branches.
  15 robust test classes pass with the check enabled (781 tests), Surefire time 66.9 s before, 36.1 s after.
  - [x] Task 6.1. In the EPnP, UPnP and DLT `…PointCorrespondencePinholeCameraRobustEstimator`: `estimatePreliminarSolutions`
    only adds the camera if `isValidSolution`, and `computeResidual` returns `reprojectionResidual`. The checker is a field of the
    listener and must be set again only when the camera instance changes (`project` may normalize the camera, which
    does not change its sign).
  - [x] Task 6.2. Update the class Javadoc of the three estimators.
- [x] Task 7. Regression tests _(java)_
  Done: PointCorrespondencePinholeCameraRobustEstimatorCheiralityTest (81 passed, about 17 s alone, more than the few
  seconds expected). The reproduction test covers RANSAC and MSAC of the three algorithms. MSAC gives no inliers data
  in 16 (EPnP) and 22 (UPnP) of 40 scenes, before and after the fix, so the inliers test skips those. The y-up test
  requires all points behind in at least 39 of 40 scenes (DLT PROMedS misses one, also without this change) and a
  median center error below 1.5 (measured 0.17 to 1.10; with the check enabled 10.8 to 149).
  - [x] Task 7.1. Create `PointCorrespondencePinholeCameraRobustEstimatorCheiralityTest`, parameterized over EPnP/UPnP/DLT and the
    five methods, with seeded scenes like those of the prototype: focal length 1000, no skewness, principal point at the origin,
    55 points in a cube of side 3 at distance 10, Gaussian noise of 0.5 px and of 0.15 in the 3D points, 20 % of outliers
    (50 px), threshold 10 px, 1000 iterations, `setSeed(1)`. About 40 scenes per case, a few seconds in total.
    - `estimate_whenNoisyPoints_returnsCameraWithMostPointsInFront`: no returned camera has most points behind.
    - `estimate_whenNoisyPoints_returnsInliersInFront`: every inlier of the inliers data is in front of the camera.
    - `estimate_whenCheiralityIsNotChecked_mayReturnCameraWithPointsBehind`: over the same scenes there is at least one, which
      proves that the scenes reproduce the issue (for the cases where the fixed seeds give one, RANSAC at least).
  - [x] Task 7.2. y-up images (y coordinate negated, exact 3D points): with the check disabled the center of the camera is
    accurate and all the points are behind it.
  - [x] Task 7.3. Setting: default value, getter and setter, `LockedException` when changed from a listener during the
    estimation; add the default to `PointCorrespondencePinholeCameraRobustEstimatorTest.constants_whenDefined_haveExpectedValues`.
  - [x] Task 7.4. Confirm that the first test fails without Task 6 (stash or temporary edit, not committed), and record it here.
  Result: without Task 6, 13 of the 15 cases of `estimate_whenNoisyPoints_returnsCameraWithMostPointsInFront` fail
  (EPnP PROMedS and UPnP LMedS have no bad camera on these scenes); with it all pass.

### Group 4 — Documentation (Parallelizable: yes, one task)

- [x] Task 8. Document the check
  - [x] Task 8.1. Run `/iru-update-docs`. In `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc`, section "Robust camera
    estimation", replace "The code does not check cheirality (the thesis' Algorithm 2.1 does)" by the new behavior, and explain
    the setting, the y-up case and why candidates are also discarded (MSAC).
  - [x] Task 8.2. Add the fix to `CHANGELOG.md` (`Unreleased`, `Fixed`, with the new methods and the y-up behavior change) and to
    `docs/modules/ROOT/pages/whats-new.adoc` as a behavior change, both linking #166.
  - Done: `pinhole-camera-estimators.adoc` (residual table and new "Cheirality check" block), `whats-new.adoc` and
    `CHANGELOG.md`. No tests (documentation only). Antora build of a scratch copy had no errors.

### Group 5 — Final validation (Parallelizable: yes, one task)

- [x] Task 9. Final gates
  - Deviation: the first full build failed in `NonDecomposedPointCorrespondencePinholeCameraRefinerTest.refine_whenValidInput_bothOverloadsReturnSameResult`
    (0 of 12 failures on the original code, 3 of 12 with the check). Its DLT scenes, and those of
    `DecomposedPointCorrespondencePinholeCameraRefinerTest`, also had points behind the true camera; both got the correction of
    Group 2 (no assertion changed). Then 24 of 24 runs of both classes passed.
  - [x] Task 9.1. Compare the time of the 15 robust test classes before and after (Surefire reports); they must not be slower
    because of scenes without solution.
  - [x] Task 9.2. Run `mvn clean install` via `iru-gate-runner` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc) and
    `mvn javadoc:javadoc -Dshow=private`; then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 9.3. Leave out of the commits the previous local changes of `.secrets.baseline` and `docs/package-lock.json`.
  - [x] Task 9.4. Report to the user the change that belongs in irurueta-numerical: `MSACRobustEstimator` minimizes the median of
    the truncated residuals, so when half of them reach the threshold all the candidates tie and the first one is kept; MSAC should
    minimize the sum of the truncated costs; also `getInliersData()` returns the data of the candidate with most inliers,
    not that of the returned one, and is null when no improving candidate had inliers. Also that irurueta-ar can remove the workaround of `AdditionalCameraEstimation`.

## Final results

- `mvn clean install`: 10063 tests, 0 failures, 3 skipped; Checkstyle, PMD, CPD and SpotBugs clean (07:27 min).
  `mvn javadoc:javadoc -Dshow=private`: no warnings. Project coverage: 95.91 % lines, 91.87 % branches.
- Security scan: no new findings (18 older entries without a triage label).
- The 15 robust camera test classes (781 tests, 4 classes at a time): 66.9 s before; 43.9, 37.1 and 35.1 s in three
  runs after, all passing.

## Evidence

Measured during Task 7:

```
Regression test scenes: 40 seeded scenes per case, 55 points, 3D noise 0.15, 2D noise 0.5 px, 20% outliers, threshold 10 px

alg   method   | check disabled (before fix)    | check enabled (after fix)     
               | most-behind / returned / threw / no-inliers | most-behind / returned / threw / no-inliers
EPNP  RANSAC   |  1 / 40 /  0 /  0 |  0 / 40 /  0 /  0
EPNP  LMEDS    |  2 / 40 /  0 /  0 |  0 / 40 /  0 /  0
EPNP  MSAC     | 16 / 40 /  0 / 16 |  0 / 40 /  0 / 16
EPNP  PROSAC   |  3 / 40 /  0 /  0 |  0 / 40 /  0 /  0
EPNP  PROMEDS  |  0 / 40 /  0 /  0 |  0 / 40 /  0 /  0
UPNP  RANSAC   |  5 / 40 /  0 /  0 |  0 / 40 /  0 /  0
UPNP  LMEDS    |  0 / 40 /  0 /  0 |  0 / 40 /  0 /  0
UPNP  MSAC     | 22 / 40 /  0 / 22 |  0 / 40 /  0 / 22
UPNP  PROSAC   |  5 / 40 /  0 /  0 |  0 / 40 /  0 /  0
UPNP  PROMEDS  |  1 / 40 /  0 /  0 |  0 / 40 /  0 /  0
DLT   RANSAC   |  9 / 40 /  0 /  0 |  0 / 40 /  0 /  0
DLT   LMEDS    |  5 / 40 /  0 /  0 |  0 / 40 /  0 /  0
DLT   MSAC     | 19 / 40 /  0 /  0 |  0 / 40 /  0 /  0
DLT   PROSAC   |  8 / 40 /  0 /  0 |  0 / 40 /  0 /  0
DLT   PROMEDS  |  4 / 40 /  0 /  0 |  0 / 40 /  0 /  0

y-up images (y negated, exact 3D points), 40 scenes per case
alg method | disabled: median centre error, scenes with all points behind, threw | enabled: median centre error, scenes with all points behind, threw
EPNP  RANSAC   | 0,224, 40/40,  0 | 20,107,  0/40,  0
EPNP  LMEDS    | 0,341, 40/40,  0 | 20,071,  0/40,  0
EPNP  MSAC     | 0,168, 40/40,  0 | 17,616,  0/40,  0
EPNP  PROSAC   | 0,225, 40/40,  0 | 20,259,  0/40,  0
EPNP  PROMEDS  | 0,302, 40/40,  0 | 20,306,  0/40,  0
UPNP  RANSAC   | 0,543, 40/40,  0 | 19,141,  0/40,  0
UPNP  LMEDS    | 1,008, 40/40,  0 | 17,531,  0/40,  0
UPNP  MSAC     | 0,524, 40/40,  0 | 10,776,  0/40,  0
UPNP  PROSAC   | 0,539, 40/40,  0 | 18,508,  0/40,  0
UPNP  PROMEDS  | 0,699, 40/40,  0 | 19,199,  0/40,  0
DLT   RANSAC   | 0,597, 40/40,  0 | 60,977,  0/40,  0
DLT   LMEDS    | 1,095, 40/40,  0 | 57,504,  0/40,  0
DLT   MSAC     | 0,611, 40/40,  0 | 12,848,  0/40,  0
DLT   PROSAC   | 0,416, 40/40,  0 | 57,085,  0/40,  0
DLT   PROMEDS  | 0,436, 39/40,  0 | 149,341,  0/40,  0

"threw" = estimations that threw RobustEstimatorException: none in any case above.
"no-inliers" = getInliersData() returned null (MSAC, same number before and after the fix).

Task 7.4: estimate_whenNoisyPoints_returnsCameraWithMostPointsInFront without Task 6 (estimator listeners reverted
to HEAD in a scratch copy): Tests run: 15, Failures: 13, e.g. "expected: <0> but was: <1>" (EPnP RANSAC),
"<16>" (EPnP MSAC), "<22>" (UPnP MSAC), "<19>" (DLT MSAC). The two passing cases are EPnP PROMedS and UPnP LMedS,
which have no bad camera before the fix on these scenes.

Test results after the fix: 15 existing robust camera test classes, 781 tests passed; Surefire time 66.9 s before,
36.1 s after (both with 4 classes in parallel). New regression test class: 81 tests passed (about 17 s alone).
```
