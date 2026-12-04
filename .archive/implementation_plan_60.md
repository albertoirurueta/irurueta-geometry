# Implementation Plan

## Task summary

Issue #60 reports random-data tests that fail now and then and pass on rerun without any code change: `ConicTest`
(one of the random closest-point tests) and `LMedSUPnPPointCorrespondencePinholeCameraRobustEstimatorTest` (one of the
`estimate_whenPlanarConfiguration…` tests). The failing methods were never recorded, so the approach is
reproduce first, then fix the tests (not the algorithms) unless a real defect shows up:

1. Build a reproduction harness that records the failing test and its random draw (seed or logged parameters).
2. Diagnose each failure: near-degenerate random configuration vs. a too-tight tolerance.
3. Fix the tests: reject degenerate draws, scale tolerances to the configuration, or fix a seed; keep the existing
   retry-over-`TIMES` pattern where it is used.
4. Sweep the sibling random-data robust-estimator tests (UPnP/EPnP × RANSAC/LMedS/MSAC/PROSAC/PROMedS) for the same
   pattern and fix those that reproduce.
5. Verify with 200 consecutive runs of every affected class, then the full `mvn clean install`.

Choices made on the user's behalf: prefer rejecting degenerate draws and scaling tolerances over a fixed seed (a fixed
seed hides the weakness rather than removing it); a fixed seed is the fallback only when a failure is inherent to the
random model. Production code is changed only if a real bug is found, with its own test and a note in the final
report.

Source: GitHub issue #60
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The affected test classes pass in, for example, 200 consecutive runs." | Task 1, Task 2, Task 3, Task 4, Task 5 |
| 2 | "Production code is unchanged, or any change to it is justified as a real bug fix with its own test." | Task 2.3, Task 3.3, Task 5.2 |
| 3 | derived: the failing test methods and the cause (degenerate draw vs. tolerance) are identified and recorded, not guessed | Task 1, Task 2.1, Task 3.1 |
| 4 | derived: the other random-data robust-estimator tests (UPnP/EPnP planar, RANSAC/MSAC/PROSAC/PROMedS variants) were checked for the same pattern | Task 4 |
| 5 | derived: tests keep their intent (still detect real regressions), and quality gates (Checkstyle, PMD, CPD, SpotBugs) and coverage stay green | Task 2.4, Task 3.4, Task 5 |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI. JUnit Jupiter tests under `src/test/java`. Antora docs
  under `docs/` (a test-only change needs no docs update).
- `src/test/java/com/irurueta/geometry/ConicTest.java`:
  - `getClosestPoint_whenRandomEllipses_satisfiesClosestPointProperties` (line ~1363): 50 draws; semi-axes 1–5,
    point within ±10, brute-force reference `bruteForceEllipse` (line ~2266) compared at `1e-3`, locus check `1e-5`,
    scale-invariance checks `1e-5`/`1e-4`.
  - `getClosestPoint_whenRandomParabolasAndHyperbolas_satisfiesClosestPointProperties` (line ~1407): 50 draws,
    `k` in 0.3–3, point within ±4; inline brute force over x in ±40 (parabola, step `1e-3`) and x in 0.001–100
    (hyperbola, step `1e-3`); tolerances `1e-3` and `1e-2`.
  - Constants: `ABSOLUTE_ERROR = 1e-6`, `MIN/MAX_RANDOM_DEGREES = ∓180`.
- `src/test/java/com/irurueta/geometry/estimators/LMedSUPnPPointCorrespondencePinholeCameraRobustEstimatorTest.java`:
  nine `estimate_whenPlanarConfiguration…` tests (lines 2360–4053). Each loops `TIMES = 10`, draws intrinsics, a
  random rotation/camera center, random 3D points on a plane, adds Gaussian outliers, and finally asserts
  `assertEquals(TIMES, numValidCameras)`, so one bad draw fails the test. Tolerances: `ABSOLUTE_ERROR = 1e-6`,
  `LARGE_ABSOLUTE_ERROR = 1e-3`, `VERY_LARGE_ABSOLUTE_ERROR = 1e-1`. Randomizers: `UniformRandomizer`,
  `GaussianRandomizer` (irurueta-statistics 1.0-SNAPSHOT; seed support must be checked before relying on it).
- Sibling tests in `src/test/java/com/irurueta/geometry/estimators/`: `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}{UPnP,EPnP}PointCorrespondencePinholeCameraRobustEstimatorTest`
  and the non-robust `UPnP…EstimatorTest`/`EPnP…EstimatorTest`.
- Precedent: `.archive/implementation_plan_54.md` (UPnP/EPnP planar ambiguity) measured flakiness by repeating the
  tests 200 times; same method used here.

## Implementation steps

### Group 1 — Reproduce (Parallelizable: yes)

- [x] Task 1. Reproduce the flaky tests and record the failures
    (reproduced; harness and instrumented copies live only in the scratchpad, no project file touched)
  - [x] Task 1.1. Check whether `UniformRandomizer`/`GaussianRandomizer` accept a seed (inspect the
    `irurueta-statistics` jar in `~/.m2/repository/com/irurueta/irurueta-statistics/`; unzip its `-sources.jar` into
    the scratchpad if present, else use `javap`). Note the result: it decides whether a fixed seed is possible.
  - [x] Task 1.2. Run `ConicTest#getClosestPoint_whenRandom*` repeatedly (e.g. 200 iterations of
    `mvn -q -Dquality.skip=true -Dtest='ConicTest#getClosestPoint_whenRandom*' test`, or a temporary local loop
    inside the test class that is NOT committed) and record each failing method, assertion message and the random
    draw (log `cx, cy, ra, rb, theta, px, py`, resp. `k, px, py`, temporarily).
  - [x] Task 1.3. Do the same for `LMedSUPnPPointCorrespondencePinholeCameraRobustEstimatorTest#estimate_whenPlanarConfiguration*`;
    record the failing method, the assertion that fails and the scene (points, intrinsics, rotation, outliers).
  - [x] Task 1.4. Delegate the repeated runs to the `iru-gate-runner` agent (or a background Bash loop) so test output
    stays out of the main context; keep only a compact failure summary. Remove any temporary logging afterwards.

  Diagnosis recorded (Group 1):
  - 1.1 Seed support: YES. `Randomizer.setSeed(long)` exists and `UniformRandomizer(Random)`/`GaussianRandomizer(Random[, mean, std])`
    accept a seeded `java.util.Random` (irurueta-statistics 1.4.1 sources).
  - 1.2 ConicTest (about 1100-1500 repeated runs of the two random tests, ~0.05% failures per random draw, ~2% per run):
    * `getClosestPoint_whenRandomEllipses_satisfiesClosestPointProperties`: `DegenerateConicException` caused by
      `RootEstimationException` thrown by production `Conic.getClosestPoint/getShortestDistance` (Laguerre quartic); at line
      1399 (scaled conic, mostly negative `scale`) and at line 1378 (unscaled conic, rarely). Not a tolerance problem.
    * `getClosestPoint_whenRandomParabolasAndHyperbolas_satisfiesClosestPointProperties`: (a) line 1428 `assertEquals(brute,
      distance, 1e-3)` for parabolas: brute-force sampling step 1e-3 in x is too coarse when the point is very close to the
      parabola at larger |x| (sampled distance 1.2e-3..2.9e-3 vs exact 3e-4..1.2e-3): test reference error. (b) one
      `DegenerateConicException` for the hyperbola with the point almost on y = -x (symmetry axis).
  - 1.3 LMedSUPnP planar: only `estimate_whenPlanarConfigurationAndNoSuggestionAndFastRefinementUsed_returnsEstimatedPinholeCamera`
    failed (~8 of 49 runs, plus 3 of 32 in an earlier batch), at `assertTrue(numValidProjections > 0)` (cams=1, proj=0) or
    `numValidCameras > 0` (cams=0); estimates always returned (covariance kept) but the camera centre is off by more than
    0.1 in 49-50 of the 50 draws.


### Group 2 — Fix ConicTest (Parallelizable: yes)

- [x] Task 2. Make the random closest-point tests in `ConicTest` deterministic-safe _(java)_
    (Conic.java: Laguerre-failure fallback + longer Newton polish; ConicTest.java: 3 tests added/updated; Conic 94.7% line coverage; Checkstyle/PMD/CPD/SpotBugs pass at verify; 250 repeated runs, 0 failures)
  - [x] Task 2.1. From Task 1.2, state the cause of each failure (e.g. near-circular ellipse with the point near the
    center, hyperbola/parabola closest point beyond the brute-force sampling range, tolerance vs. brute-force step).
  - [x] Task 2.2. Fix in `ConicTest.java`: reject degenerate draws (e.g. skip a draw when `|ra - rb|` is tiny and the
    point is within a small radius of the center; skip points whose closest point would fall outside the sampled
    range), and/or scale tolerances to the configuration (e.g. brute-force tolerance proportional to the sampling
    step and curvature). Keep 50 effective draws (retry the draw instead of skipping when possible).
  - [x] Task 2.3. If the diagnosis shows a genuine defect in `Conic.getClosestPoint`/`getShortestDistance`, fix it in
    `Conic.java` with its own test and report it to the user; otherwise leave production code untouched.
  - [x] Task 2.4. Keep test intent: the locus, distance, no-closer-sample and scale-invariance checks still run on
    every accepted draw. Follow the repository conventions (`final var`, method names
    `methodBeingTested_whenCondition_expectedResult`, private helpers after `@Test` methods).

### Group 3 — Fix LMedS UPnP planar tests (Parallelizable: yes)

- [x] Task 3. Make the LMedS UPnP planar estimator tests stable _(java)_
    (test-only fix in LMedSUPnPPointCorrespondencePinholeCameraRobustEstimatorTest; production untouched; 200 consecutive runs of the 9 planar tests, 0 failures; mvn verify -Dtest=... passes Checkstyle/PMD/CPD/SpotBugs, 51 tests)
  - [x] Task 3.1. From Task 1.3, state the cause (e.g. nearly collinear planar points, plane nearly edge-on to the
    camera, camera center close to the plane, tolerance too tight for the noise level).
  - [x] Task 3.2. Fix in `LMedSUPnPPointCorrespondencePinholeCameraRobustEstimatorTest.java` (all nine planar tests if
    they share the cause; extract a `private` helper for the shared degenerate-scene check rather than copy-pasting):
    reject degenerate scenes (minimum point spread / minimum angle between plane and viewing direction), and/or relax
    tolerances proportionally; keep the existing retry-over-`TIMES` pattern.
  - [x] Task 3.3. If a real estimator defect is found (not a degenerate scene), fix it in production code with its own
    test and report it; otherwise leave production code untouched.
  - [x] Task 3.4. Keep test intent: estimation of intrinsics, rotation, center and reprojection must still be asserted
    on every accepted scene.

  Diagnosis and fix (Group 3):
  - Cause: the test scene generator was broken, not the estimator. The slanted plane was obtained by rotating the plane
    around the world origin, so the centroid no longer lay on it and, with `y = -(a*x + c*z + d)/b` and `b` about 1e-4,
    points were huge and in ~68% of draws all behind the camera (the rest nearly at infinity). The estimator was only
    right in ~3 of 60 draws (centre error 0.03 to 5 even for in-front scenes), so the FastRefinement test (only
    5 * TIMES attempts) failed ~15% of runs. The ResultRefined variant has 50 * TIMES attempts, which hid it.
  - Fix: private helper `generatePlanarPointsInFrontOfCamera` (plane re-anchored at the centroid with the slanted
    orientation, points drawn in an in-plane orthonormal basis, depth/4 half extent, asserts locus and in front of
    camera) used by all nine tests. With it 60/60 draws recover the camera in all three refinement modes.
  - Production code unchanged (no real estimator defect found).


### Group 4 — Sweep sibling tests (Parallelizable: no — depends on the helper/criteria chosen in Groups 2 and 3)

- [x] Task 4. Check the other random-data robust-estimator tests for the same pattern _(java)_
    (tests-only; 10 robust estimator test classes changed: comparison tolerance in all, focal-length retry guard in 4 UPnP classes; production untouched)
  - [x] Task 4.1. Run each sibling class (`RANSAC`/`MSAC`/`PROSAC`/`PROMedS` x `UPnP`/`EPnP`, `LMedSEPnP...`, and the
    non-robust UPnP/EPnP estimator tests) about 50-200 times, recording failures.
  - [x] Task 4.2. Apply the fix pattern to any class that fails.
  - [x] Task 4.3. Summarize in the final report which classes were checked and which needed a change.

  Diagnosis and fix (Group 4):
  - Checked (50 full-class runs each): EPnP and UPnP non-robust estimator tests, the 5 EPnP robust and 4 UPnP robust
    (RANSAC/MSAC/PROSAC/PROMedS) classes, plus LMedSEPnP; then 200 runs of the general EPnP tests. The planar-generator
    defect of Group 3 is not present in the siblings (non-robust UPnP already uses `randomPointInPlane`; robust EPnP/UPnP
    siblings have no `Plane`-based scenes). Failures found: MSACEPnP (3 in ~450 runs: 2 `Suggested*WithFastRefinement`, 1
    `GeneralNoSuggestion`), RANSACEPnP (1 in 200), PROMedSUPnP (1 in 200, unguarded focal-length assert).
  - Cause 1 (measured with a scratch replica of the scene, 600 draws): the "suggested center/rotation" tests compared
    `distance(noSuggestion) >= distance(suggested)` over `TIMES = 10` attempts. When both estimates are exact up to noise it
    is a coin flip (49-50% per attempt, 0.5^10 per test run). Fixed in all 10 robust classes with a tolerance
    `+ ABSOLUTE_ERROR`.
  - Cause 2: unguarded `assertEquals(focalLength, ...)` inside an attempt loop (RANSAC/PROSAC/PROMedS/LMedS UPnP
    `GeneralNoSuggestion`): now `continue` on a bad draw as the other tests do.
  - Not changed (reported): general scenes put the camera centre in the same cube as the points, so ~45-48% of points are
    behind the camera in every draw; estimates still pass. One unexplained 1-in-250 MSACEPnP `GeneralNoSuggestion`
    failure (`numValidProjections > 0`) was not reproduced.

### Group 5 — Validate (Parallelizable: yes)

- [x] Task 5. Validate the fix over repeated runs and the full build
  - [x] Task 5.1. Run each modified test class 200 consecutive times (delegate to `iru-gate-runner`); all runs must pass.
  - [x] Task 5.2. Confirm `git diff --stat` shows only `src/test/java` changes (plus any justified production fix and
    its test).
  - [x] Task 5.3. Run `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, tests, coverage); then
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` so the regenerated build info is
    not committed.
