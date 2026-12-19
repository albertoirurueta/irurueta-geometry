# Implementation plan: undistort never returns a wrong point beyond the fold (#129)

## Task summary

Some lens distortion models return a wrong undistorted point, without an exception, when the distorted point is beyond
the fold of the model (where the distorted radius stops growing), and one rejects valid points. `undistort` must return
the point on the branch connected to the origin, or throw `DistortionException`.

Source: GitHub issue #129
Base branch: develop
Evidence: none

Decisions:

- **Newton based models** (Brown-Conrady, rational, thin prism fisheye): fix `DistortionNewtonSolver`, so the three are
  fixed at once. The fast path (Newton from the distorted point) is kept, its result is validated, and a continuation
  from the origin is used when it fails. A prototype scanned about 546,000 points (radial, tangential, rational; fixed
  and random coefficients; with tangential terms only inside the fold): no wrong point, and only 13 valid points rejected (12 with tangential terms, 1 next to a
  fold). Cost: about 0.1 us per point instead of 0.04 us.
- **`KannalaBrandtDistortion`: no change of behaviour.** It already searches only up to its fold. In the case of the
  issue (k1 = -0.9) the fold is at r = 0.697, so (0.8, 0) is beyond it, and its image (0.39827) is also the image of
  0.5993, which is inside. Nothing in the distorted point can distinguish them, so 0.5993 is the right answer. This is
  documented as an intentional limitation, as the acceptance criteria allow.
- **`RadialDistortion` (chosen by the user):** `undistort` keeps its signature and its results. A new public method
  tells whether an un-distorted point is valid, and the Javadoc documents how to use it.
- No irurueta dependency has a multidimensional root finder or a continuation method (already stated in the Javadoc of
  the solver), so this stays here. Such a root finder would belong in irurueta-numerical.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "For each case of the table, the result is the expected one, or the limitation is kept on purpose and documented in the Javadoc." | unit tests `BrownConradyDistortionTest`, `DivisionDistortionTest`, `KannalaBrandtDistortionTest`, `RadialDistortionTest` | Task 1, Task 2, Task 3, Task 4 | text |
| 2 | "A test scans coefficients and radii, and checks that `undistort(distort(p))` is `p` inside the fold and that no wrong point is returned without an exception." | unit test `DistortionFoldTest` | Task 5 | text |
| 3 | "`lens-distortion.adoc` (section on the fold) is updated." | `/iru-build-docs` builds without warnings; manual: read the section | Task 6 | none |

## Current code state

All in `src/main/java/com/irurueta/geometry/distortion/` (tests in the same package of `src/test/java`):

- `DistortionNewtonSolver.solve(map, xd, yd, maxIters, tolerance, result)`: package-private damped Newton that starts at
  the target and checks `det J > 0` only at the iterates where it takes a step, never at the returned point nor between
  the origin and it. Used by `BrownConradyDistortion`, `RationalDistortion` (whose map is NaN where the denominator is
  not positive) and `ThinPrismFisheyeDistortion` (in its fisheye plane, then it requires `t < pi/2`).
- `DivisionDistortion.undistort`: closed form, only checks `1 + lambda r_d^2 > 0`.
- `KannalaBrandtDistortion`: `computeMaxAngle()` finds the fold when parameters are set, `solveTheta` searches up to it.
- `RadialDistortion.undistort(Point2D, Point2D, int, double)`: fixed point iteration without any check; it declares no
  checked exception. It also diverges for strong pincushion: with k1 = 0.5 the image of 1.5 returns 2.36.
- `InverseDistortion` and `DistortedPinholeCamera` delegate and propagate `DistortionException`: no change needed.
- `RationalDistortionTest.undistort_whenDenominatorIsNotPositive_throwsDistortionException` expects an exception for
  (1, 0) with k4 = -1, but that point is the image of r = 0.618 (`r / (1 - r^2) = 1`), which is inside the pole. It
  pins the defect of the issue (the start is beyond the pole) and must change.
- Docs: `docs/modules/ROOT/pages/lens-distortion.adoc` (`[#newton]`, `[#fold]`, `[#fixed-point]`) and the pages of the
  models describe the defects as they are today.

## Implementation steps

### Group 1 — Fix the models (Parallelizable: yes)

- [x] **Task 1. Make `DistortionNewtonSolver` return only points of the branch of the origin** _(java)_ — DistortionNewtonSolver, Brown-Conrady/Rational/ThinPrismFisheye Javadoc; tests in DistortionNewtonSolverTest and model tests (96.4% line / 90% branch on the solver, 97-100% on the models); no new quality issues.
  - [x] Task 1.1. In `DistortionNewtonSolver.java`, split `solve` in private helpers, keeping its signature, the "Non finite
    input" check and the minimum tolerance:
    1. *Fast path*: Newton from the target, as now, but abandoned (no exception) when the residual or the determinant is
       not valid, or when the full step does not decrease the residual (a step that needs damping is the sign of a
       start in a wrong place). If `maxIters` full steps are not enough, keep throwing "Newton iterations did not converge".
       The halving and `MIN_STEP_FRACTION` are removed.
    2. *Validation*: accept the result only if `isConnected(map, 0, 0, x, y, ...)` (Task 1.2).
    3. *Continuation* otherwise: start at `p = (0, 0)`, `s = 0`, `ds = 0.25` and follow `F(p) = F(0) + s (target - F(0))`
       up to `s = 1`. For each step run undamped Newton from the last accepted point. Reject the step if a determinant
       is not valid, if the length of the Newton step of iteration `i` exceeds `first * 0.5^i`, if `maxIters` is reached,
       or if the last and the new points are not connected. Accepted: double `ds`. Rejected: halve the step that was
       actually taken (`ds = (nextS - s) / 2`). When `ds < 1e-12` throw
       `DistortionException("Point is beyond the fold of the distortion model")`.
       Besides the tolerance on the residual, accept convergence when a Newton step (not the first) is below 4 ulps
       of the largest coordinate: next to a pole the residual cannot reach the tolerance because of rounding.
    "Valid" means that the image and `det J` are finite and `det J > 0`.
  - [x] Task 1.2. Add the package-private helper that checks that the determinant is positive along a segment, adaptively:
    ```java
    /** Whether det J stays positive along the segment from a to b. */
    static boolean isConnected(PlaneMap map, double ax, double ay, double bx, double by)
    // n = max(2, ceil(length / 0.25)) intervals; false if length is not finite or n > 1024
    // each interval: evaluate the midpoint; valid if
    //   |detMid - (detA + detB) / 2| <= 0.5 * min(detA, detMid, detB)
    // otherwise split it in two and repeat, up to a depth of 24 (then false)
    ```
    A dip of the determinant between two samples changes the midpoint with respect to the linear interpolation, so it
    is refined. In the continuation use 1 initial interval instead of 2. Name the constants and document why each value
    was chosen. Pass reusable buffers: do not allocate per sample, as this runs for every pixel.
  - [x] Task 1.3. Update the Javadoc of the solver (algorithm, limits: the check is sampled, and with strong tangential
    terms the straight path may cross the fold and a valid point is then rejected, never replaced by a wrong one;
    `maxIters` applies to the fast path and to each step of the continuation) and the un-distortion paragraphs of
    `BrownConradyDistortion`, `RationalDistortion` and `ThinPrismFisheyeDistortion`, which say that they start at the distorted point.
  - [x] Task 1.4. Tests in `DistortionNewtonSolverTest`: the start beyond the fold is solved, the outer branch is rejected, a
    start beyond a pole is solved, a map with `F(0) != 0` goes through the continuation, and `isConnected` is false for a
    narrow dip that the first samples miss, for a too long segment and for a non finite one. Existing tests must pass.
  - [x] Task 1.5. Tests in `BrownConradyDistortionTest`: `(-1, 0.4)` at (0.6, 0) throws, and with `(0.5, -0.3)` the image of
    (1.1, 0) returns 1.1 within 1e-9. In `RationalDistortionTest` replace
    `undistort_whenDenominatorIsNotPositive_throwsDistortionException` by
    `undistort_whenDistortedPointIsBeyondPole_returnsPointBeforePole` (expects (sqrt(5) - 1) / 2). Add a case of the
    outer branch to `ThinPrismFisheyeDistortionTest`.
- [x] **Task 2. Reject points beyond the fold in `DivisionDistortion.undistort`** _(java)_ — tests in DivisionDistortionTest (100% line, 80% branch); no new quality issues.
  - [x] Task 2.1. Throw `DistortionException("Point is beyond the fold of the distortion model")` when
    `lambda * r_d^2 > 1 + 8 ulp(1)`. The margin is needed because the image of the fold itself can exceed 1 by rounding.
    Update the Javadoc (class validity range and `@throws`).
  - [x] Task 2.2. Tests in `DivisionDistortionTest`: lambda = 1 at (2, 0) throws; the fold itself (`distort` of (0.5, 0)) is
    still un-distorted, for several lambdas and directions; negative lambda does not change.
- [x] **Task 3. Document and test the limitation of `KannalaBrandtDistortion`** _(java)_ — Javadoc and test in KannalaBrandtDistortion/Test (97.5% line, 100% branch); no new quality issues.
  - [x] Task 3.1. Javadoc of the class and of `undistort`: the image of a point beyond the fold may also be the image of a
    point inside it, and then the inner one is returned, so `undistort(distort(p))` is not `p` for points beyond the
    fold. Include the numbers of the issue. No change of behaviour. — Javadoc and test in KannalaBrandtDistortion/Test (97.5% line, 100% branch); no new quality issues.
  - [x] Task 3.2. Test in `KannalaBrandtDistortionTest`: k1 = -0.9, the image of (0.8, 0) returns 0.5993 and distorting it
    again gives the same distorted point; a distorted radius above the maximum throws. — Javadoc and test in KannalaBrandtDistortion/Test (97.5% line, 100% branch); no new quality issues.

### Group 2 — Validity check of the radial model (Parallelizable: yes)

- [x] **Task 4. Add a validity check to `RadialDistortion`** _(java)_ — RadialDistortion (isUndistortedPointValid, Javadoc), tests in RadialDistortionTest (8 added; class 93.8% line, 91.4% branch); mvn clean install passes incl. Checkstyle/PMD/SpotBugs/CPD/Javadoc.
  - [x] Task 4.1. Add (uses `DistortionNewtonSolver.isConnected` of Task 1.2 with the radial map in normalised coordinates):
    ```java
    /** Whether undistortedPoint is the point that distorts to distortedPoint, before the fold of the model. */
    public boolean isUndistortedPointValid(Point2D distortedPoint, Point2D undistortedPoint, double tolerance)
    ```
    It returns true only if distorting `undistortedPoint` gives `distortedPoint` within `tolerance` (a distance in the
    units of the points, i.e. pixels) and the segment from the center to it, normalised with the intrinsic parameters,
    does not cross the fold. Non finite values return false. `IllegalArgumentException` if tolerance is not positive.
    Do not modify the results of either `undistort`.
  - [x] Task 4.2. Javadoc: the class and both `undistort` methods say that a wrong point may be returned beyond the fold, or when
    the fixed point iteration diverges (strong pincushion), that no exception is thrown for compatibility, and how to
    detect it, with a short example. Mention `BrownConradyDistortion` with `p1 = p2 = 0` as the alternative that throws.
  - [x] Task 4.3. Tests in `RadialDistortionTest`: k1 = -0.3 at radius 0.8 is not valid; a point beyond the fold that maps to the
    same distorted point is not valid; k1 = 0.5 with the image of 1.5 is not valid; a normal point is valid, also with
    pixel intrinsics, center and skew; no parameters; non finite values; tolerance not positive throws.

### Group 3 — Scan of all the models (Parallelizable: yes)

- [x] **Task 5. Add `DistortionFoldTest`** _(java)_ — new DistortionFoldTest (7 tests, about 4.4 s; test-only class, no production code changed); mvn clean install passes incl. Checkstyle/PMD/SpotBugs/CPD/Javadoc.
  - [x] Task 5.1. New test class `src/test/java/com/irurueta/geometry/distortion/DistortionFoldTest.java`. For a deterministic grid
    of coefficients of each model with a fold (Brown-Conrady with and without tangential terms, rational, Kannala-Brandt,
    thin prism fisheye, division) and several directions, find the fold along the direction with a fine scan that does
    not use the code under test (numerical derivative of the distorted radius, or of the map), then check that:
    inside the fold (fractions 0.05 to 0.99 of its radius) `undistort(distort(p))` is `p`; and for distorted radii from
    below to far beyond the maximum, the result is either an exception or a point before the fold whose image is the
    input. For `RadialDistortion` check that `isUndistortedPointValid` is true exactly for the points that are right.
  - [x] Task 5.2. Keep it below a few seconds, and report model, coefficients and radius in the assertion messages. If a valid
    point with tangential terms is rejected (documented limitation), do not hide it with a loose assertion: use
    moderate tangential coefficients in the grid.

### Group 4 — Documentation (Parallelizable: yes)

- [x] **Task 6. Update the documentation and the changelog** _(docs)_ — lens-distortion, the six model pages, CHANGELOG.md and whats-new.adoc updated with numbers run against the library; Antora build and Mermaid validation without warnings.
  - [x] Task 6.1. `lens-distortion.adoc`: section `[#fold]` (remove the two failures that are fixed, explain the validation and
    the continuation, the sampled check and its limits, `DivisionDistortion`, Kannala-Brandt beyond the fold, and the
    validity check of `RadialDistortion`), `[#newton]` (algorithm, constants, flowchart, exceptions, cost) and
    `[#fixed-point]`, plus the summary lines near line 174. Every printed number must come from running the library.
  - [x] Task 6.2. Pages of the models: `distortion-brown-conrady.adoc`, `distortion-rational.adoc` (a distorted point beyond the
    pole is now solved), `distortion-thin-prism-fisheye.adoc`, `distortion-division.adoc` (the pitfall and the flow of
    `undistort`), `distortion-kannala-brandt.adoc` and `distortion-radial.adoc`.
  - [x] Task 6.3. Add the entries of #129 to `CHANGELOG.md` (`Unreleased`, Fixed, and Added for the new method) and `whats-new.adoc`.
  - [x] Task 6.4. Run `/iru-update-docs` on the branch to catch any other page, and check that the site builds without warnings.

Verification of each group: `iru-gate-runner` for the tests, coverage and quality; at the end `mvn clean install` and
`mvn javadoc:javadoc -Dshow=private`. Then restore
`src/main/resources/com/irurueta/geometry/build-info.properties`, which must not be committed.
