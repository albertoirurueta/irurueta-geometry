# Implementation plan: lens distortion models handle invalid arguments in the same way (#130)

## Task summary

The lens distortion models do not handle non-finite points and invalid arguments in the same way: some return
`(NaN, NaN)`, others throw, and `RadialDistortion.setIntrinsic` stores the new values before it throws. After this change
every model throws `DistortionException` for a point with a `NaN` or infinite coordinate, every model rejects a `NaN`
tolerance, and a setter that throws leaves the instance as it was.

Source: GitHub issue #130
Base branch: develop
Evidence: none

Decisions:

- **Single contract (chosen by the user):** `distort` and `undistort` of every model throw `DistortionException` when a
  coordinate of the point is not finite, or when the result is not finite (overflow of a finite but huge point). The
  output point is not modified when they throw.
- **`RadialDistortion` declares `throws DistortionException` (chosen by the user, knowing that it breaks the source
  compatibility of callers):** in `distort(Point2D, Point2D)` and in both `undistort`. It must be listed as a breaking
  change in the changelog. It is binary compatible, and the class has not been released yet in this library (it was moved
  from irurueta-ar in the unreleased version). The behaviour beyond the fold decided in #129 is **not** changed: a wrong
  but finite point is still returned, and `isUndistortedPointValid` detects it.
- **Extra scope (chosen by the user):** the setters of `RadialDistortionEstimator` keep their values when they throw;
  `RadialDistortion` rejects non-finite intrinsic parameters; results that overflow throw.
- **Non-finite intrinsics in members without a checked exception:** `RadialDistortion.setCenter`, `setSkew` and the
  constructors `(k1, k2, center)` and `(kParams, center)` declare no exception and swallow `RadialDistortionException`
  ("never happens"), so a rejected value would be ignored silently. They throw `IllegalArgumentException` (unchecked) with
  the `RadialDistortionException` as its cause. The members that declare `RadialDistortionException` throw it.
- **Where the check goes:** `NormalizedDistortion` is the only entry point of the other six models, so they are fixed at
  once there. The protected `distort(double, double, double[])` methods keep their own checks of the formula.
- `RadialDistortion` still accepts non-finite *coefficients* (not requested); now they make `distort` throw.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "One documented behaviour for non-finite input, with a test for each model." | unit tests in `NormalizedDistortionTest`, the test of each of the seven models and `DistortedPinholeCameraTest` | Task 1, Task 2, Task 4, Task 5 | text |
| 2 | "`RadialDistortion` rejects a `NaN` tolerance." | unit test `RadialDistortionTest` | Task 2 | text |
| 3 | "`setIntrinsic` keeps the previous values when it throws." | unit tests `RadialDistortionTest`, `RadialDistortionEstimatorTest` | Task 2, Task 3 | text |
| 4 | "The pages of the models are updated." | `/iru-build-docs` builds without warnings; manual: read the changed passages | Task 5 | none |
| 5 | derived: finite points whose result overflows throw `DistortionException` instead of returning `NaN` or a wrong `(0, 0)` | unit tests of the models | Task 1, Task 2 | text |
| 6 | derived: `RadialDistortion` rejects non-finite intrinsic parameters and stays as it was | unit test `RadialDistortionTest` | Task 2 | text |

## Current code state

Main classes in `src/main/java/com/irurueta/geometry/distortion/`, tests in the same package of `src/test/java`.
Behaviour measured with the library:

| Model | `distort` infinite | `distort` NaN | `distort` (1e200, 0) | `undistort` non-finite |
|---|---|---|---|---|
| `RadialDistortion` | NaN | NaN | NaN | NaN |
| `BrownConradyDistortion` | NaN | NaN | NaN | throws |
| `ThinPrismFisheyeDistortion` | NaN | NaN | **(0, 0)**, wrong | throws |
| `RationalDistortion` | NaN (k4, k5, k6 > 0) or throws | throws | NaN or throws | throws |
| `DivisionDistortion` | NaN (lambda < 0) or throws | throws | **(0, 0)**, wrong (lambda < 0), or throws | throws |
| `KannalaBrandtDistortion`, `FieldOfViewDistortion` | throws | throws | right result | throws |

- `NormalizedDistortion` (base of six models): `distort(Point2D, Point2D)` and `undistort(Point2D, Point2D, int, double)`
  call the protected methods on doubles and store the result without checks. It already rejects a `NaN` tolerance.
- `ThinPrismFisheyeDistortion.distort` computes `r = sqrt(x^2 + y^2)`, which overflows to infinity, so
  `atan(r) / r = 0`. `DivisionDistortion.distort` has a radicand of `+infinity`, so its scale is 0. Both give a finite wrong
  result, which a check of the result cannot detect.
- `RadialDistortion` extends `Distortion` directly. `setIntrinsic(Point2D, double, double, double)` assigns the four fields
  and then inverts the matrix into `kInv`. With focal length 0 it throws `RadialDistortionException` with the fields
  changed and `kInv` not. With `NaN`, infinite or 1e-320 values `Utils.inverse` does not throw, and every point becomes
  `NaN`. `undistort` writes the initial estimate in the output point before iterating.
- `RadialDistortionEstimator.setInternalIntrinsic` (package `estimators`) has the same defect as `setIntrinsic`.
- `RadialDistortionRobustEstimator.RobustListener.computeResidual` calls `RadialDistortion.distort`, so it must handle the
  new checked exception. `DistortionRobustEstimator.computeResidual` already returns `Double.MAX_VALUE` in that case.
- `DistortionException(String)` exists. `DistortionNewtonSolver.solve` already throws it with "Non finite input".
- `DistortedPinholeCamera` and `InverseDistortion` delegate and declare `DistortionException`: no change of code.
- Tests that call `distort`/`undistort` on a `RadialDistortion` and may stop compiling: `RadialDistortionTest`,
  `DistortionFoldTest`, `DistortionTest`, `DistortedPinholeCameraTest`, `RadialDistortionRefinerTest`, and, in `estimators`,
  `RadialDistortionTestData`, `RadialDistortionNoiseTestSupport` and the tests of the LMSE, weighted, RANSAC, LMedS, MSAC,
  PROSAC and PROMedS radial estimators.

## Implementation steps

General rules: follow `CLAUDE.md` (`final var`, members ordered by visibility, test names
`method_whenCondition_expectedResult`, no `volatile`). Restore
`src/main/resources/com/irurueta/geometry/build-info.properties` with `git checkout --` after any build.

### Group 1 — Fix the models and the estimators (Parallelizable: no — Task 2 changes signatures used across the tests, so the project does not compile until it is complete, and Task 4 tests the result of Tasks 1 and 2)

- [x] **Task 1. Check non-finite points and results in the normalised models** _(java)_ — implemented; tests in NormalizedDistortionTest and the six model tests (NormalizedDistortion 100% line/branch, ThinPrism 100%, Division 100%/90%); full verify passes with Checkstyle, PMD, SpotBugs, CPD and javadoc -Dshow=private clean.
  - [x] Task 1.1. In `NormalizedDistortion.java`, make `distort(Point2D, Point2D)` and
    `undistort(Point2D, Point2D, int, double)` throw `DistortionException("Non finite input")` when a coordinate of the input
    is not finite, and `DistortionException("Non finite result")` when a coordinate of the result is not finite, before
    writing the output point. Arguments (`maxIters`, `tolerance`) are still checked first. Use a private static helper, e.g.:

    ```java
    private static void checkFinite(final double x, final double y, final String message) throws DistortionException {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            throw new DistortionException(message);
        }
    }
    ```
  - [x] Task 1.2. In `ThinPrismFisheyeDistortion.distort(double, double, double[])`, throw `DistortionException` when the
    radius is not finite (declare it in the signature). Keep `Math.sqrt`: `Math.hypot` is slower in this hot path.
  - [x] Task 1.3. In `DivisionDistortion.distort(double, double, double[])`, throw when the radicand is not finite, not only
    when it is `NaN`.
  - [x] Task 1.4. Document the contract in the Javadoc: the class Javadoc and the `@throws` of the public methods of
    `NormalizedDistortion`, and the class Javadoc and abstract `distort`/`undistort` of `Distortion` (non-finite points or
    results raise `DistortionException`, and the output point is not modified).
  - [x] Task 1.5. Tests. In `NormalizedDistortionTest`: non-finite input and non-finite result, both directions, output point
    unchanged, and a point at infinity (`HomogeneousPoint2D(1, 0, 0)`). In each of `BrownConradyDistortionTest`,
    `RationalDistortionTest` (k4, k5, k6 > 0, and only k4), `KannalaBrandtDistortionTest`, `FieldOfViewDistortionTest`,
    `ThinPrismFisheyeDistortionTest` and `DivisionDistortionTest` (negative, zero and positive lambda):
    `distort_whenPointIsNotFinite_throwsDistortionException` and `undistort_whenPointIsNotFinite_throwsDistortionException`,
    with `NaN` and both infinities in each coordinate (reuse the existing tests when they already cover it). Overflow with
    (1e200, 0): Brown-Conrady, rational (k4, k5, k6 > 0), thin prism and division throw; Kannala-Brandt (about pi/2 with
    zero coefficients) and field of view (1.74533 with omega 0.9) return the right finite point.

- [x] **Task 2. Make `RadialDistortion` consistent with the other models** _(java)_ — implemented; tests in RadialDistortionTest, RANSACRadialDistortionRobustEstimatorTest, callers fixed in tests (RadialDistortion 98.4% line / 92.3% branch); full verify clean.
  - [x] Task 2.1. In `RadialDistortion.java`, declare `throws DistortionException` in `distort(Point2D, Point2D)`,
    `undistort(Point2D, Point2D)` and `undistort(Point2D, Point2D, int, double)`. Check that the inhomogeneous coordinates of
    the input are finite before normalising it or writing the output ("Non finite input"), and that the result is finite
    before writing it ("Non finite result"; this includes `1 + s = 0` in `undistort`). Do not write the initial estimate in
    `undistortedPoint`: use the homogeneous coordinates of the distorted point directly. Results of valid points must not
    change, and input and output may still be the same instance.
  - [x] Task 2.2. In `undistort(..., maxIters, tolerance)` reject a `NaN` tolerance:
    `if (Double.isNaN(tolerance) || tolerance <= 0.0) throw new IllegalArgumentException()`.
  - [x] Task 2.3. In `isUndistortedPointValid`, return `false` when the internal call to `distort` throws
    `DistortionException` (its contract is to return `false` for non-finite values). It keeps declaring no exception.
  - [x] Task 2.4. In `setIntrinsic(Point2D, double, double, double)`, check that the center (if not null), focal lengths and
    skew are finite, build the matrix from the parameters, invert it into a **new** `Matrix`, check that the inverse is
    finite, and only then assign the five fields. Any failure throws `RadialDistortionException` with nothing changed.
  - [x] Task 2.5. `setCenter`, `setSkew` and the constructors `(k1, k2, center)` and `(kParams, center)`: replace the
    swallowed exception with `IllegalArgumentException` (cause: the `RadialDistortionException`), using one private helper.
    The catch of the constructors that only use default values stays.
  - [x] Task 2.6. In `setFromPointsAndCenter`, call `setIntrinsic` before assigning `kParams`, so that a failure leaves the
    instance as it was.
  - [x] Task 2.7. In `RadialDistortionRobustEstimator.RobustListener.computeResidual`, return `Double.MAX_VALUE` when
    `distort` throws `DistortionException` or the residual is not finite, as `DistortionRobustEstimator.computeResidual` does.
  - [x] Task 2.8. Update the Javadoc of `RadialDistortion`: the class paragraph "Wrong points" and both `undistort` say that no
    checked exception is declared. Now `DistortionException` is thrown for non-finite input or result, while a wrong finite
    point beyond the fold is still returned. Add the `@throws` of every changed member.
  - [x] Task 2.9. Fix the callers in the tests listed in "Current code state" that stop compiling (add `throws`). Do not
    weaken any assertion.
  - [x] Task 2.10. Tests in `RadialDistortionTest`: non-finite point in `distort` and both `undistort` (output point unchanged);
    overflow with (1e200, 0); `1 + s = 0` (k1 = -1, point (1, 0)); `NaN` tolerance; `setIntrinsic`,
    `setHorizontalFocalLength` and `setVerticalFocalLength` with 0, `NaN`, infinity and 1e-320 keep all the values and the
    result of `distort`; `setCenter`, `setSkew` and the two constructors with non-finite values throw
    `IllegalArgumentException`, and the setters keep the values; `setFromPointsAndCenter` that fails keeps coefficients and
    intrinsics; `isUndistortedPointValid` returns `false` when `distort` overflows. In
    `RadialDistortionRobustEstimatorTest` (or the RANSAC one): an estimation with a non-finite point among many valid ones
    still succeeds and the point is an outlier.

- [x] **Task 3. Keep the values of `RadialDistortionEstimator` when a setter throws** _(java)_ — implemented; test in RadialDistortionEstimatorTest (RadialDistortionEstimator 90.2% line); full verify clean.
  - [x] Task 3.1. In `RadialDistortionEstimator.setInternalIntrinsic`, build the matrix from the parameters, invert it into a
    new `Matrix` and assign the fields (including the protected `kInv`) only after it succeeds. Do not add the finite checks
    here: its `setDistortionCenter` and `setSkew` swallow the exception, and `estimate()` already throws for non-finite data.
  - [x] Task 3.2. State in the Javadoc of the setters that the previous values are kept when they throw.
  - [x] Task 3.3. Tests in `RadialDistortionEstimatorTest`: `setIntrinsic`, `setHorizontalFocalLength` and
    `setVerticalFocalLength` with 0 throw `RadialDistortionException` and keep center, focal lengths and skew, and a later
    `estimate()` gives the same result as before the failed call.

- [x] **Task 4. Test the contract through the classes that delegate** _(java)_ — DistortedPinholeCameraTest and InverseDistortionTest added; full suite 7867 tests, 0 failures; javadoc -Dshow=private no warnings.
  - [x] Task 4.1. In `DistortedPinholeCameraTest`: `project` of a point in the plane of the camera center (1, 0, 0) throws
    `DistortionException` for the seven models, created with `Distortion.create`.
  - [x] Task 4.2. In `InverseDistortionTest`: a non-finite point throws `DistortionException` in both directions, also when the
    wrapped distortion is a `RadialDistortion`.
  - [x] Task 4.3. Run the tests of `com.irurueta.geometry.distortion`, its `estimators` and `com.irurueta.geometry.refiners` with
    the `iru-gate-runner` agent (`/iru-java-test`), and `mvn javadoc:javadoc -Dshow=private`, which must give no warnings.

### Group 2 — Documentation (Parallelizable: yes)

- [x] **Task 5. Update the documentation and the changelog** — 12 pages, CHANGELOG.md and whats-new.adoc updated; Antora build with no warnings; 34 Mermaid diagrams valid.
  - [x] Task 5.1. Run `/iru-update-docs` (target: antora) for the pages below, in `docs/modules/ROOT/pages/`:
    - `lens-distortion.adoc`: the "Failures" convention (line 173 onwards) states the single contract; the paragraph of the
      defaults (line 293) no longer excepts the `NaN` tolerance; "Fixed point iteration" (line 320) no longer says that the
      signature declares no exception.
    - `distortion-radial.adoc`: section on the intrinsics (line 119), "Detecting a wrong point" (line 204), details of
      `undistort` (line 277), table of degenerate inputs (line 303) and numerical considerations (line 345).
    - `distortion-brown-conrady.adoc`, `distortion-rational.adoc`, `distortion-thin-prism-fisheye.adoc`,
      `distortion-division.adoc` (also its flowchart), `distortion-kannala-brandt.adoc`, `distortion-field-of-view.adoc`:
      tables or lists of failures (non-finite point, overflow).
    - `distorted-pinhole-camera.adoc` (lines 241 and 273): every model throws `DistortionException`.
    - `distortion-estimators-radial.adoc` (line 95): the setters keep the previous values. `distortion-estimators-robust.adoc`
      (line 282): the radial residual is `Double.MAX_VALUE` too when the point cannot be distorted.
  - [x] Task 5.2. Add the change to `CHANGELOG.md` (`[Unreleased]`: "Changed" for the **breaking** signatures of
    `RadialDistortion`, "Fixed" for the rest) and to the "Unreleased" section of `whats-new.adoc`, with a link to #130.
  - [x] Task 5.3. Check that every Java snippet that uses `RadialDistortion` in the changed pages is still right, and build the
    site with `/iru-build-docs` without warnings.
