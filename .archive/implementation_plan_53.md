# Implementation Plan

## Task summary

`AbstractPnPPinholeCameraEstimator.computeWorldControlPointsAndPointConfiguration()` decides that 3D points are planar
only when `|s[0]| >= |s[2]| * planarThreshold` (default `INITIAL_PLANAR_THRESHOLD = 1e13`), where `s` are the singular
values of the centered covariance matrix. For points lying exactly on a plane but whose coordinates are large compared
with their spread, floating-point rounding (centroid/covariance accumulation and the SVD's absolute error of roughly
`eps * s[0]`) leaves `s[2]` above `s[0] / 1e13`. The set is then treated as general; EPnP/UPnP either throw
`PinholeCameraEstimatorException` or return a wrong camera (about 77 units off in the reported case). Two of 50 seeded
scenes in `EPnPPointCorrespondencePinholeCameraEstimatorTest.testEstimatePlanarReturnsSolutionInFrontOfCamera` trigger it,
and that test currently skips them.

Goal: make planar detection scale-aware so exactly planar points are always detected as planar regardless of their
distance from the origin, then remove the skips from the regression test.

Approach chosen (open to challenge at review): keep the public API and the meaning of `planarThreshold` for well-scaled
data, and add a numerical noise floor to the comparison. The configuration is planar when
`|s[2]| <= max(|s[0]| / planarThreshold, noiseFloor)`, where `noiseFloor` is derived from machine epsilon and the
magnitude of the data (largest absolute coordinate of the points relative to the centroid and the centroid itself, and
`s[0]`), i.e. the smallest `s[2]` that rounding alone can produce. The exact noise-floor expression is fixed in Task 1
from measurements on the two failing scenes rather than guessed. This was preferred over a plane-fit residual because it
changes a single comparison, reuses the already computed SVD, and keeps `planarThreshold` semantics. If Task 1 shows the
noise floor cannot be separated from genuinely non-planar scenes, fall back to the issue's alternative (fit the plane
from the principal axes and compare the maximum point-to-plane distance with the point spread).

Source: GitHub issue #53
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Points that lie **exactly** on a plane, but whose coordinates are large compared with their spread" are detected as planar (issue problem statement) | Task 1, Task 2 |
| 2 | "Once fixed, the skip in the regression test above can be removed." | Task 3 |
| 3 | derived: genuinely non-planar (general) configurations are still detected as general and the existing estimator tests keep passing | Task 2.3, Task 4 |
| 4 | derived: public API (`getPlanarThreshold`, `setPlanarThreshold`, `isPlanar`, `INITIAL_PLANAR_THRESHOLD = 1e13`) is unchanged | Task 2, Task 4 |
| 5 | derived: library quality gates (Checkstyle, PMD, CPD, SpotBugs) and coverage stay green | Task 4 |

## Current code state

- `src/main/java/com/irurueta/geometry/estimators/AbstractPnPPinholeCameraEstimator.java`
  - `INITIAL_PLANAR_THRESHOLD = 1e13` (line ~45); `planarThreshold` field with `get/setPlanarThreshold` (lines ~244-267).
  - `computeWorldControlPointsAndPointConfiguration()` (line ~827): computes `Point3D.centroid(points3D)`, accumulates
    covariance `c11..c33` from `point - centroid`, divides by `n`, runs `SingularValueDecomposer` (irurueta-algebra
    1.4.1) and applies the planar check at line ~884:
    `!planarConfigurationAllowed || Math.abs(singularValues[0]) < Math.abs(singularValues[2]) * planarThreshold`
    -> general (4 control points, `isPlanar = false`), otherwise planar (3 control points, `isPlanar = true`).
  - The Javadoc of `getPlanarThreshold`/`setPlanarThreshold` and of the method describe the ratio criterion.
- Callers: `EPnPPointCorrespondencePinholeCameraEstimator` (line ~291) and `UPnPPointCorrespondencePinholeCameraEstimator`
  (line ~278); the RANSAC/LMedS/MSAC/PROSAC/PROMedS EPnP/UPnP robust estimators only forward `planarThreshold`.
- Tests: `src/test/java/com/irurueta/geometry/estimators/EPnPPointCorrespondencePinholeCameraEstimatorTest.java`
  - `testEstimatePlanarReturnsSolutionInFrontOfCamera` (line ~1254) uses `PLANAR_REGRESSION_SEED = 42`,
    `PLANAR_REGRESSION_TIMES = 50`, `PLANAR_REGRESSION_POINTS = 20`, `PLANAR_REGRESSION_CENTER_ERROR = 1e-3`; it
    `continue`s on `PinholeCameraEstimatorException` (line ~1303) and when `!estimator.isPlanar()` (line ~1306), and
    finally asserts `numPlanar >= PLANAR_REGRESSION_TIMES / 2`.
  - Default-threshold assertions (`1e13`) and `testGetSetPlanarThreshold` exist in the UPnP, EPnP and robust-estimator
    tests and must keep passing unchanged.
- Docs: `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc` (Antora); check whether it describes planar detection.
- Project: Java 21 library, Maven without wrapper, single module; `mvn clean install` runs Checkstyle/PMD/CPD/SpotBugs.
- Dependencies: reuse `Matrix` and `SingularValueDecomposer` from irurueta-algebra; no new linear-algebra code is needed.

## Implementation steps

### Group 1 — Diagnose and fix planar detection (Parallelizable: yes, single task)

- [x] Task 1. Measure the failure and fix the planar check in `computeWorldControlPointsAndPointConfiguration` _(java)_
  - [x] Task 1.1. In a scratch test (not committed), rebuild the 50 seeded scenes of
    `testEstimatePlanarReturnsSolutionInFrontOfCamera` and print, for the scenes where `isPlanar()` is false or
    `estimate()` throws, `s[0]`, `s[2]`, `s[0]/s[2]`, the largest absolute coordinate and the centroid norm; do the
    same for the scenes detected correctly. Use it to choose the noise-floor expression (expected shape:
    `noiseFloor = (K * eps * scale)^2` with `scale` the largest absolute coordinate, plus a term `K2 * eps * s[0]`
    for the SVD's own absolute error) and constants with a clear safety margin on both sides. Delete the scratch test.
  - [x] Task 1.2. Edit `AbstractPnPPinholeCameraEstimator.computeWorldControlPointsAndPointConfiguration()` so the
    planar condition becomes
    `|s[2]| <= max(|s[0]| / planarThreshold, noiseFloor)` (keeping `!planarConfigurationAllowed` -> general). Compute
    `scale` while accumulating the covariance (max of `|x|,|y|,|z|` over the points and the centroid). Keep
    `planarThreshold` semantics for well-scaled data. Explain the noise floor in a comment/Javadoc (why rounding
    makes `s[2]` non-zero for exactly planar data far from the origin).
  - [x] Task 1.3. Update the Javadoc of `getPlanarThreshold`, `setPlanarThreshold` and
    `computeWorldControlPointsAndPointConfiguration` to state that the ratio criterion is combined with a rounding
    noise floor that scales with the coordinate magnitude. Do not use `volatile`/synchronization; keep the public API.
  - [x] Task 1.4. If 1.1 shows the noise floor cannot separate exactly planar from slightly non-planar scenes, use the
    fallback: after the SVD, take the plane normal from `v` column 2 and compare the maximum point-to-plane distance
    with the point spread (`sqrt(s[0])`), still honoring `planarThreshold`; record the reason in the Javadoc.

### Group 2 — Tests (Parallelizable: yes, single task; depends on Group 1)
  - Note: AbstractPnPPinholeCameraEstimator.java (noiseFloor = 1e3*eps*(sqrt(s0)+scale)^2; measured max 16x on exactly planar scenes); also removed skips in EPnP test (anticipates Task 3); full suite 4130 tests pass, Checkstyle/PMD clean; group-level coverage/license validation pending.

- [x] Task 2. Remove skips and add targeted tests _(java)_
  - [x] Task 2.1. In `EPnPPointCorrespondencePinholeCameraEstimatorTest.testEstimatePlanarReturnsSolutionInFrontOfCamera`
    remove the `catch (PinholeCameraEstimatorException) { continue; }` and the `if (!estimator.isPlanar()) { continue; }`
    skips so every scene must be detected as planar and estimated; assert `estimator.isPlanar()` and set
    `numPlanar` expectation to `PLANAR_REGRESSION_TIMES` (drop the `>= TIMES / 2` slack and its comment).
  - [x] Task 2.2. Add a focused test with exactly planar points far from the origin (coordinates around 1e3-1e4 with
    spread around 1) asserting `isPlanar()`; mirror it in `UPnPPointCorrespondencePinholeCameraEstimatorTest` since it
    shares the method.
  - [x] Task 2.3. Add a test with clearly non-planar points (small but real out-of-plane offset well above the noise
    floor, e.g. 1e-3 relative) at both small and large magnitude asserting `isPlanar()` is false, and one with
    `setPlanarConfigurationAllowed(false)` asserting general even for planar points.
  - [x] Task 2.4. Keep `@Test` methods before `private` helpers in the test classes (project member-order convention).
  - [x] Task 2.5. Run the touched tests by delegating to the `iru-gate-runner` agent
    (`Skill iru-java-test` with selectors `EPnPPointCorrespondencePinholeCameraEstimatorTest`,
    `UPnPPointCorrespondencePinholeCameraEstimatorTest`) so output stays out of the main context.
  - Note: tests added in EPnP and UPnP test classes (far-origin planar, non-planar small/large, planar-not-allowed); 76 tests pass in both classes, verify (Checkstyle/PMD/CPD/SpotBugs) green; helper moved after tests.

### Group 3 — Regression run, documentation and quality (Parallelizable: no — validates the combined result of Groups 1 and 2)

- [x] Task 3. Run the whole estimators test package _(java)_ — 14 PnP test classes (EPnP/UPnP estimators + RANSAC/LMedS/MSAC/PROSAC/PROMedS robust variants), 557 tests, 0 failures/errors/skips; no files touched.
  - [x] Task 3.1. Delegate to `iru-gate-runner` (`iru-java-test`) the EPnP/UPnP robust estimator tests
    (`*EPnPPointCorrespondencePinholeCameraRobustEstimatorTest`, `*UPnPPointCorrespondencePinholeCameraRobustEstimatorTest`)
    and the PnP estimator tests to confirm no estimator started misclassifying scenes.
- [x] Task 4. Quality gates and coverage _(java)_ — `mvn clean verify` BUILD SUCCESS: 4136 tests pass, Checkstyle/PMD/CPD/SpotBugs 0 issues (baseline 0); Javadoc build clean; license headers present. Coverage (PnP tests): AbstractPnPPinholeCameraEstimator 95.9% line / 91.7% branch, both outcomes of the planar `max(...)` condition and the scale loop covered; EPnP 97.9%/89.7%, UPnP 98.3%/92.5%. build-info.properties restored after every build. No files touched.
  - [x] Task 4.1. Run Checkstyle/PMD/CPD/SpotBugs via `iru-java-code-quality` (or `mvn verify`) and fix violations; run
    `iru-java-coverage` on `AbstractPnPPinholeCameraEstimator` and keep coverage at or above 80% (both branches of the
    new `max(...)` comparison covered).
  - [x] Task 4.2. Run `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` after any Maven
    build; never commit that change.
- [x] Task 5. Update documentation and changelog — `CHANGELOG.md` `Fixed` entry under Unreleased (#53); `pinhole-camera-estimators.adoc` does not describe planar detection (only mentions EPnP's 4 non-coplanar minimum), so no Antora page changed and no docs build needed; `whats-new.adoc` lists no fixes, left unchanged.
  - [x] Task 5.1. Run `/iru-update-docs`; if `docs/modules/ROOT/pages/pinhole-camera-estimators.adoc` describes planar
    detection, describe the scale-aware noise floor; add a `Fixed` entry to `CHANGELOG.md` under the unreleased section
    (issue #53).
