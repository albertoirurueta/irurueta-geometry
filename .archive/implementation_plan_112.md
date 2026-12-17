# Implementation Plan

## Task summary

`irurueta-geometry` has no lens distortion type. The only one in the irurueta family (`RadialDistortion`, radial only) lives
in irurueta-ar, so irurueta-geometry-io cannot use it for COLMAP, NVM, Bundler and Meshroom cameras.

Goal: move the distortion model from irurueta-ar to a new package `com.irurueta.geometry.distortion`, add the models used by
the common tools with a uniform parameter API, and support the inverse convention of VisualSfM NVM.

Source: GitHub issue #112
Base branch: develop
Evidence: text; target: pr

Choices made with the user:
- **Package:** `com.irurueta.geometry.distortion` for models; the moved estimators go to the existing
  `com.irurueta.geometry.estimators`.
- **Optional scope included:** FOV, thin prism fisheye, division model and `DistortedPinholeCamera`.
- **Estimators:** `LMSERadialDistortionEstimator` **and** `WeightedRadialDistortionEstimator` move here, with their base class,
  listener, type enum and exception, so `RadialDistortion.setFromPointsAndCenter` and `RadialDistortionEstimator.create(type)`
  stay complete. The robust estimators stay in irurueta-ar. (This differs from irurueta-ar#41, which expects all of them to
  stay there.)
- **NVM:** an `InverseDistortion` wrapper swaps `distort` and `undistort` of any model.

Choices made on the user's behalf (challenge them in review):
- **`RadialDistortion.undistort` keeps its defaults** (20 iterations, tolerance `1e-5`), because irurueta-ar#41 requires the
  same numeric results. With those defaults it does *not* reach the `1e-9` of the acceptance criteria. The existing overload
  with explicit iterations and tolerance does, and so does `BrownConradyDistortion` with `p1 = p2 = 0`. The Javadoc says so.
- **Three defects of the old `RadialDistortion` are fixed while moving it:**
  1. `setK1` does nothing when a parameter already exists.
  2. The constructor from points never sets the intrinsics: focal lengths are 0 and `distort` throws `NullPointerException`.
  3. `setFromPointsAndCenter` changes the center but not the inverse intrinsic matrix, and ignores the focal lengths and skew
     of the instance. With the default intrinsics the estimated parameters do not change.
- **Parameter order follows OpenCV/COLMAP** (`k1, k2, p1, p2, k3, ...`), not the order in the issue table, so that
  coefficients read from those tools can be passed as they are.
- **New models work only in normalised coordinates.** Pixels are handled by `DistortedPinholeCamera`.
- **A failed iterative `undistort` of a new model throws `DistortionException`** instead of returning a wrong point.
  `RadialDistortion` keeps returning its last estimate.
- **`DistortedPinholeCamera` does not extend `Camera`:** a distorted line is not a line, so most of that contract cannot hold.
- **Local Newton solver:** irurueta-numerical only has single-variable root finders, so the 2-variable one is written here.
  Report to the user: "a multidimensional Newton-Raphson root finder in irurueta-numerical".

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`distort` and `undistort` for each model match reference values from OpenCV (...) or COLMAP within 1e-9 in normalised coordinates." | unit tests of each model against the Appendix values (OpenCV 4.14.0, COLMAP 3.13.0). The division model is in neither tool: 40-digit mpmath values of the published formula | Task 1.8, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8 | text |
| 2 | "The `undistort(distort(p))` round trip converges within tolerance over the usual field of view." | unit tests over a grid of points, per model | Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9 | text |
| 3 | "Javadoc for every model gives its formula, parameter order and validity range." | Javadoc build (`mvn javadoc:javadoc -Dshow=private`), manual: read each class Javadoc | Task 1, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 12 | text |
| 4 | "The irurueta-ar tests still pass, using the moved classes." | run the irurueta-ar calibration tests in a scratch copy that uses the moved classes | Task 1.8, Task 13 | text |
| 5 | derived: every kind can be created from a `DistortionKind` and a documented parameter array, and stays `Serializable` | unit tests `DistortionTest` and one serialization test per class | Task 1, Task 9, Task 10 | text |
| 6 | derived: the NVM convention (parameter applied to the distorted point) is supported and documented | unit test `InverseDistortionTest`; docs page | Task 9, Task 14 | text |
| 7 | derived: points can be projected and back-projected with a camera plus a distortion | unit test `DistortedPinholeCameraTest` | Task 11 | text |

## Current code state

- **Sources to move**, in the sibling checkout `../irurueta-ar` (branch `develop`; read
  only, never modify it):
  - `src/main/java/com/irurueta/ar/calibration/`: `Distortion` (abstract: `distort`/`undistort` for points and lists,
    `canDistort`, `canUndistort`, `getKind`), `DistortionKind` (only `BROWN_RADIAL_DISTORTION`), `DistortionException`,
    `RadialDistortion`, `RadialDistortionException`.
  - `src/main/java/com/irurueta/ar/calibration/estimators/`: `RadialDistortionEstimator`, `LMSERadialDistortionEstimator`,
    `WeightedRadialDistortionEstimator`, `RadialDistortionEstimatorListener`, `RadialDistortionEstimatorType`,
    `RadialDistortionEstimatorException`.
  - Tests with matching names under `src/test/java`. They use `testXxx` names, which Checkstyle rejects here.
- **`RadialDistortion`** works in pixels: it stores a center, focal lengths and skew, normalises with `K^-1` only to compute `r`,
  and scales the offset from the center. With the default intrinsics (focal 1, skew 0, no center) it works in normalised
  coordinates. `kParams` may be `null`.
- **In this repository** nothing handles distortion. `docs/modules/ROOT/pages/pinhole-camera.adoc` (TIP at line 45) says
  `PinholeCamera` does not model it.
- `PinholeCamera` (`src/main/java/com/irurueta/geometry/PinholeCamera.java`) is linear and `Serializable`.
  `getIntrinsicParameters()` needs `decompose()` first (`areIntrinsicParametersAvailable()`).
- Exceptions derive from `GeometryException`, estimator exceptions from
  `com.irurueta.geometry.estimators.GeometryEstimatorException`. `LockedException`, `NotReadyException` and
  `NotSupportedException` already exist here.
- Dependencies to reuse: `Utils.inverse`/`Utils.solve` and `Matrix` (algebra), `WeightSelection` (numerical), sorting, and
  `SafeNewtonRaphsonSingleRootEstimator` (numerical `roots` package).
- `.secrets.baseline` has an uncommitted line-number change of the user: do not revert or edit it by hand.

## Implementation steps

Rules for every task: follow `CLAUDE.md` (no `m` prefixes, member order by visibility, `final var`, test names
`methodBeingTested_whenCondition_expectedResult`, no `volatile`, documented constructors, license header). Run tests through
the `iru-gate-runner` agent with `iru-java-test`. The compiler and SpotBugs decide whether a `serialVersionUID` is needed;
follow what other `Serializable` classes here do.

### Group 1 — Move the existing model and its estimators

Parallelizable: yes (single task: the classes depend on each other and must land together)

- [x] **Task 1. Move the distortion model and the LMSE and weighted estimators** _(java)_ — implemented and validated: mvn clean install green (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc); line coverage 87-100% on moved classes (RadialDistortion 93%, Distortion 100%); no quality issues left. Duplicated LMSE/weighted row-building extracted to RadialDistortionEstimator.fillRows.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/distortion/package-info.java` describing the package, coordinate
    convention and models. Update the Javadoc of `com.irurueta.geometry.estimators` only if it lists its contents.
  - [x] Task 1.2. Add `DistortionException extends GeometryException` and
    `RadialDistortionException extends DistortionException` with the four usual constructors.
  - [x] Task 1.3. Add `DistortionKind` with one value per model and the documented parameter order of each:

    | Value | Parameters |
    |---|---|
    | `BROWN_RADIAL_DISTORTION` | any number of `k` |
    | `BROWN_CONRADY_DISTORTION` | `k1, k2, p1, p2, k3` |
    | `RATIONAL_DISTORTION` | `k1, k2, p1, p2, k3, k4, k5, k6` |
    | `KANNALA_BRANDT_DISTORTION` | `k1, k2, k3, k4` |
    | `FIELD_OF_VIEW_DISTORTION` | `omega` |
    | `THIN_PRISM_FISHEYE_DISTORTION` | `k1, k2, p1, p2, k3, k4, sx1, sy1` |
    | `DIVISION_DISTORTION` | `lambda` |

    Add `int getNumParameters()` and the constant `VARIABLE_NUM_PARAMETERS = -1`, returned by `BROWN_RADIAL_DISTORTION`.
  - [x] Task 1.4. Move `Distortion`, make it `Serializable`, and add these abstract methods with Javadoc:
    `double[] getParameters()` (a new array, never `null`), `void setParameters(double[])` (`IllegalArgumentException` for
    `null` or a wrong length), `boolean isDistortClosedForm()` and `boolean isUndistortClosedForm()`. Add a documented
    `protected` no-argument constructor. The static factory comes in Task 10.
  - [x] Task 1.5. Move `RadialDistortion` with its whole public API and numeric behaviour. Implement the new methods
    (`getParameters()` copies `kParams`, or returns an empty array if `null`; `distort` closed form, `undistort` iterative).
    Fix the three defects listed in the Task summary:

    ```java
    public void setK1(final double k1) {
        if (kParams == null || kParams.length < 1) {
            kParams = new double[1];
        }
        kParams[0] = k1;
    }
    ```

    The constructor from points calls `this()` first. `setFromPointsAndCenter` gives the estimator the current focal lengths
    and skew with the new center, and then calls `setIntrinsic(distortionCenter, ...)`.
    Javadoc: formula `x_d = x_u + (x_u - c) * (k1 r^2 + k2 r^4 + ...)`, parameter order, validity (monotonic radius), default
    accuracy of `undistort` and how to get more. Correct the wrong `canDistort` Javadoc ("always returns false").
  - [x] Task 1.6. Move the six estimator classes to `com.irurueta.geometry.estimators`.
    `RadialDistortionEstimatorException` extends `GeometryEstimatorException`. Reset `locked` in a `finally` block. Document
    in the base class that instances are not thread-safe.
  - [x] Task 1.7. Port the tests of all moved classes, renamed to the naming convention and split where a test covers several
    cases. Put `SerializationHelper` copies where needed (each test package has its own).
  - [x] Task 1.8. Add new `RadialDistortionTest` cases:
    - the `RADIAL` Appendix values: `distort` within `1e-9`; `undistort(d, u, 200, 1e-14)` within `1e-9`;
    - `setK1` over existing parameters keeps the other ones;
    - the constructor from points leaves a usable instance (`distort` works, focal lengths are 1);
    - `setFromPointsAndCenter` with focal lengths other than 1 recovers `k1`, `k2`;
    - `getParameters`/`setParameters`, including `null`.

### Group 2 — Base of the new models

Parallelizable: yes (single task)

- [x] **Task 2. Add `NormalizedDistortion` and `DistortionNewtonSolver`** _(java)_
  - [x] Task 2.1. Add the package-private final class `DistortionNewtonSolver`, which inverts a plane map
    `(x, y) -> (x_d, y_d)` with damped Newton steps:

    ```java
    @FunctionalInterface
    interface PlaneMap {
        /** result = {xd, yd, dxd/dx, dxd/dy, dyd/dx, dyd/dy}. */
        void evaluate(double x, double y, double[] result);
    }

    static void solve(PlaneMap map, double xd, double yd, int maxIters, double tolerance, double[] result)
            throws DistortionException
    ```

    - Start at `(xd, yd)`. Stop when the residual norm is `<= tolerance`.
    - Each step solves the 2x2 system by Cramer's rule. Explain in a comment why `Utils.solve` is not used (allocations for
      every pixel). Halve the step while the residual does not decrease (give up below `1e-6` of the full step).
    - Throw `DistortionException` when the Jacobian determinant is `<= 0` or not finite (the point is beyond the fold of the
      model, where the inverse is not unique), when there is no convergence, or when the input is not finite.
    - Justify the class in its Javadoc: irurueta-numerical has no multidimensional root finder.
    - A Python prototype of this algorithm (numeric Jacobian, tolerance `1e-12`) converged in at most 5 iterations with
      errors below `2e-12` on `[-0.7, 0.7]^2` for Brown-Conrady, rational and pincushion parameters.
  - [x] Task 2.2. Add `public abstract class NormalizedDistortion extends Distortion`, the base of the models that work in
    normalised coordinates:
    - `DEFAULT_MAX_ITERS = 50`, `DEFAULT_TOLERANCE = 1e-12`;
    - holds the parameter array, checked against `getKind().getNumParameters()`; non-finite values throw
      `IllegalArgumentException`; `getParameters()` returns a copy;
    - `distort(Point2D, Point2D)`, `undistort(Point2D, Point2D)` and
      `undistort(Point2D, Point2D, int maxIters, double tolerance)` (`IllegalArgumentException` if not positive), all safe when
      both arguments are the same instance;
    - `protected abstract void distort(double x, double y, double[] result) throws DistortionException` and
      `protected abstract void undistort(double x, double y, int maxIters, double tolerance, double[] result) throws DistortionException`;
    - `canDistort()` and `canUndistort()` return `true`.
  - [x] Task 2.3. Add `DistortionNewtonSolverTest` (identity, known affine map, a fold, no convergence, non-finite input) and
    `NormalizedDistortionTest` with a small test subclass (validation, copies, same instance as input and output).
  - Done: DistortionNewtonSolver, NormalizedDistortion and their tests (100% line coverage, branch 21/22 and 16/16); mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; no secrets flagged.

### Group 3 — Models

Parallelizable: yes (each task has its own class and test)

Each model class extends `NormalizedDistortion`, has a no-argument constructor (all zeros = no distortion), a constructor with
named parameters, one with `double[]`, getters and setters per parameter, and Javadoc with formula, parameter order, validity
range, tools that use it, and which direction is iterative. Each test covers: constructors, accessors, wrong lengths, kind,
closed-form flags, Appendix values in both directions within `1e-9`, a round trip on a grid, zero parameters, the origin, and
serialization. Notation: `r^2 = x^2 + y^2`, `theta = atan(r)`.

- [x] **Task 3. `BrownConradyDistortion`** _(java)_ — implemented with BrownConradyDistortionTest; validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage. `f = 1 + k1 r^2 + k2 r^4 + k3 r^6`,
  `x_d = x f + 2 p1 x y + p2 (r^2 + 2 x^2)`, `y_d = y f + p1 (r^2 + 2 y^2) + 2 p2 x y`. `undistort`: Newton solver with the
  analytic Jacobian. Also test that `p1 = p2 = 0` gives the `RADIAL` Appendix values.
- [x] **Task 4. `RationalDistortion`** _(java)_ — as Task 3 with
  `f = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6)`. A denominator `<= 0` throws `DistortionException`.
  Also test that `k4 = k5 = k6 = 0` matches `BROWN_CONRADY`. Implemented (RationalDistortion, RationalDistortionTest); validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage.
- [x] **Task 5. `KannalaBrandtDistortion`** _(java)_ — `theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)`,
  `x_d = x theta_d / r` (identity at `r = 0`). `undistort`: solve `theta` in `[0, pi/2]` with
  `SafeNewtonRaphsonSingleRootEstimator` and the analytic derivative, then `x = tan(theta) x_d / theta_d`.
  - Pass the tolerance to the estimator. `maxIters` has no effect because the estimator has its own limit: document it.
  - Wrap its exceptions in `DistortionException`. A `theta_d` without a root below `pi/2` is outside the field of view of a
    plane in normalised coordinates: `DistortionException`.
  - Grid up to `r = 1.5` (about 56 degrees), plus a point at 80 degrees.
  - Done: `KannalaBrandtDistortion` and `KannalaBrandtDistortionTest` (18 tests pass); validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage.
- [x] **Task 6. `FieldOfViewDistortion`** _(java)_ — `r_d = atan(2 r tan(omega / 2)) / omega`,
  `r = tan(r_d omega) / (2 tan(omega / 2))`; closed form both ways; `0 <= omega < pi`, otherwise `IllegalArgumentException`.
  Use a series or the identity when `omega` or `r` is near 0 so that it neither divides by zero nor loses precision (test
  `omega = 1e-9` and `r = 1e-9`). `r_d omega >= pi/2` throws `DistortionException`.
  - Done: FieldOfViewDistortion and FieldOfViewDistortionTest implemented (22 tests pass); validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage.
- [x] **Task 7. `ThinPrismFisheyeDistortion`** _(java)_ (implemented, tests added; validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage) — map `(x, y)` to `(u, v) = (theta x / r, theta y / r)`, with
  `t^2 = u^2 + v^2` and `f = 1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8`:
  `x_d = u f + 2 p1 u v + p2 (t^2 + 2 u^2) + sx1 t^2`, `y_d = v f + p1 (t^2 + 2 v^2) + 2 p2 u v + sy1 t^2`. `undistort`:
  Newton solver in the `(u, v)` plane, then `x = tan(t) u / t`; `t >= pi/2` throws `DistortionException`. Also test that
  `p = s = 0` matches `KANNALA_BRANDT`.
- [x] **Task 8. `DivisionDistortion`** _(java)_ (implemented, tests added; validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage) — `x_u = x_d / (1 + lambda r_d^2)` and
  `x_d = 2 x_u / (1 + sqrt(1 - 4 lambda r_u^2))`; closed form both ways. A negative root argument or a denominator `<= 0` throws
  `DistortionException`. Reference: Fitzgibbon 2001.
- [x] **Task 9. `InverseDistortion`** _(java)_ — `extends Distortion`, wraps a non-null `Distortion` (`getDistortion()`):
  `distort` calls `undistort` of the wrapped model and the reverse; `canDistort`/`canUndistort` and the closed-form flags are
  swapped; `getParameters`/`setParameters`/`getKind` delegate (document that `getKind()` is the kind of the *wrapped* model, so
  the direction must be stored separately).
  - Javadoc example for NVM: `new InverseDistortion(new BrownConradyDistortion(k, 0.0, 0.0, 0.0, 0.0))`, where
    `x_u = x_d (1 + k r_d^2)` is closed form and `distort` is iterative.
  - Tests: NVM formula, round trip, double inversion, flags, `null`, serialization.
  - Done: InverseDistortion and InverseDistortionTest (tests written against RadialDistortion(k, 0.0) as the BrownConrady stand-in); validated: mvn clean install passes with Checkstyle, PMD, CPD, SpotBugs and Javadoc; 100% line coverage.

### Group 4 — Classes built on the models

Parallelizable: yes (different files)

- [x] **Task 10. Factory in `Distortion`** _(java)_
  - Done: Distortion.create, DistortionTest (parameterized over all kinds); Distortion 100% lines, no new quality issues.
  - [x] Task 10.1. Add `public static Distortion create(DistortionKind kind, double[] parameters)` with a `switch` over every
    kind; `null` arguments or a wrong length throw `IllegalArgumentException`. The caller's array is not kept.
  - [x] Task 10.2. Add `DistortionTest`: a parameterized test over all `DistortionKind` values (class, kind, parameters,
    independence from the input array) and the list overloads of `distort`/`undistort`, including lists of different size.
- [x] **Task 11. `DistortedPinholeCamera`** _(java)_ — `implements Serializable`, in `com.irurueta.geometry.distortion`
  - Done: DistortedPinholeCamera and DistortedPinholeCameraTest; 97% line coverage; mvn clean install passes (Checkstyle, PMD, CPD, SpotBugs, Javadoc).
  - [x] Task 11.1. Holds a `PinholeCamera` and a `Distortion` (both non-null, with getters and setters). Methods, each with a
    variant that stores into a provided instance:
    - `Point2D project(Point3D)`, `List<Point2D> project(List<Point3D>)`: linear projection, then `distort`;
    - `Point3D backProject(Point2D)`: `undistort`, then `PinholeCamera.backProject`;
    - `Point2D distort(Point2D)` and `Point2D undistort(Point2D)` between ideal and distorted **pixels**.

    Pixels are converted with the intrinsics of the camera: `y = (v - cy) / fy`, `x = (u - cx - s y) / fx`, and back. If
    `areIntrinsicParametersAvailable()` is false, call `decompose(true, false)`. Read the intrinsics on each call, because the
    camera can change. Declare `CameraException`, `DistortionException` and `NotSupportedException`.
  - [x] Task 11.2. Document: the distortion must be in normalised coordinates (a `RadialDistortion` with its own focal length
    would apply it twice); points at 90 degrees or more from the optical axis and points behind the camera are not supported by
    the fisheye models here; and why it does not extend `Camera`.
  - [x] Task 11.3. Add `DistortedPinholeCameraTest`: zero distortion equals `PinholeCamera`; the projection of
    `(x, y, 1)`-type points equals the Appendix value multiplied by a known `K` with skew, for Brown-Conrady and fisheye;
    the back-projected ray projects to the same pixel; a rotated and translated camera; a camera built from a raw matrix
    (not decomposed); equivalence with `RadialDistortion` in pixels with the same intrinsics; lists; nulls; serialization.

### Group 5 — Validation

Parallelizable: no — Task 13 installs the artifact that Task 12 validates

- [x] **Task 12. Full build and Javadoc** _(java)_ — mvn clean install green (7037 tests, Checkstyle/PMD/CPD/SpotBugs 0 violations, no cpd-exclusions change); javadoc -Dshow=private BUILD SUCCESS; build-info.properties restored.
  - [x] Task 12.1. Run `mvn clean install` with all quality gates and `mvn javadoc:javadoc -Dshow=private`. Fix every
    violation. Prefer sharing code over new `cpd-exclusions.txt` lines; add lines only for inherent duplication, with a reason.
  - [x] Task 12.2. Restore `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).
- [x] **Task 13. Check compatibility with irurueta-ar** (scratch copy only, nothing committed) — done in scratchpad ar-copy: baseline 555 tests (with geometry 1.7.0-SNAPSHOT and its transitive deps aligned: 1 flaky failure DualAbsoluteQuadricTest; without aligning: 24 NoSuchMethod Utils.isUpperTriangular errors from algebra 1.4.1); after moving: 510 tests (45 removed with the moved classes), 0 failures.
  - [x] Task 13.1. Copy `../irurueta-ar` (without `target` and `.git`) into a new
    directory of the session scratchpad. Never modify or build in the original. Set `irurueta-geometry` to `1.7.0-SNAPSHOT`
    there and record a baseline: calibration tests (`com.irurueta.ar.calibration.**`) with its own classes.
  - [x] Task 13.2. In the copy, delete the moved classes and their old tests, fix imports (and `catch` clauses, since the
    exceptions now derive from `GeometryException`), and run the same tests. Report differences with the baseline. A failure
    that is also in the baseline is not caused by this change.
  - [x] Task 13.3. Write down in the final report the source changes irurueta-ar needs, as input for irurueta-ar#41: imports,
    the exception hierarchy, and that the LMSE and weighted estimators moved too.

### Group 6 — Documentation

Parallelizable: yes (single task)

- [x] **Task 14. Documentation** — new page lens-distortion.adoc, nav, pinhole-camera TIP, reference, estimators, whats-new, CHANGELOG; Antora build clean, no warnings.
  - [x] Task 14.1. Run `/iru-update-docs` for a new page `docs/modules/ROOT/pages/lens-distortion.adoc` (linked in `nav.adoc`
    after `pinhole-camera.adoc`): models with formulas, parameter order and validity; closed form or iterative table; mapping
    from COLMAP, OpenCV, Bundler, Meshroom and NVM to kinds and parameters (with the parameters that are filled with zeros);
    the inverse convention; code examples including `DistortedPinholeCamera`.
  - [x] Task 14.2. Replace the TIP at line 45 of `pinhole-camera.adoc` with a link to the page; add Brown 1971, Kannala-Brandt
    2006, Devernay-Faugeras 2001, Fitzgibbon 2001 and the OpenCV and COLMAP documentation to `reference.adoc`, reusing any
    entry that already exists; mention the radial distortion estimators in `estimators.adoc`.
  - [x] Task 14.3. Add entries to `CHANGELOG.md` (`[Unreleased]`, Added) and `whats-new.adoc` (Unreleased), including the three
    `RadialDistortion` fixes with respect to irurueta-ar.
  - [x] Task 14.4. Build the site with `/iru-build-docs`.

## Appendix: reference values

Generated with `opencv-python-headless` 4.14.0 (`projectPoints`, `undistortPoints`, `fisheye.*`) and `pycolmap` 3.13.0, focal
length 1 and principal point 0. They agree with a 40-digit evaluation of the formulas above within `2e-16`. The tools recover
the undistorted point within `1e-10`. State the tool and version in a comment of each test. The origin maps to the origin in
every model.

| Undistorted | `RADIAL` (COLMAP): `-0.25, 0.08` | `BROWN_CONRADY` (OpenCV): `-0.28, 0.09, 0.0012, -0.0008, -0.012` |
|---|---|---|
| 0.1, -0.2 | 0.09877, -0.19754 | 0.09851835, -0.1970567 |
| 0.3, 0.25 | 0.28912065, 0.240933875 | 0.28771915106875, 0.24005062589062498 |
| -0.45, 0.35 | -0.41724, 0.32452 | -0.414104440625, 0.322269009375 |
| 0.5, -0.5 | 0.4475, -0.4475 | 0.4391, -0.4389 |
| -0.6, -0.4 | -0.5349792, -0.3566528 | -0.5266452224, -0.3501954816 |

| Undistorted | `RATIONAL` (OpenCV and COLMAP): `0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.06, 0.004` | `DIVISION` (mpmath): `-0.2` |
|---|---|---|
| 0.1, -0.2 | 0.09888339503247923, -0.19780179006495843 | 0.09901951359278482, -0.19803902718556965 |
| 0.3, 0.25 | 0.2904694497763388, 0.24233999981361568 | 0.2913689220453877, 0.2428074350378231 |
| -0.45, 0.35 | -0.42030809745329023, 0.3270362980192257 | -0.42402882472678527, 0.3298001970097219 |
| 0.5, -0.5 | 0.44531606467870644, -0.44521606467870645 | 0.458039891549808, -0.458039891549808 |
| -0.6, -0.4 | -0.5340705544638797, -0.35516303630925317 | -0.5479557186100423, -0.3653038124066949 |

| Undistorted | `KANNALA_BRANDT` (OpenCV and COLMAP): `-0.035, 0.012, -0.006, 0.001` | `FIELD_OF_VIEW` (COLMAP): `0.9` | `THIN_PRISM_FISHEYE` (COLMAP): `-0.035, 0.012, 0.0012, -0.0008, -0.006, 0.001, 0.0005, -0.0007` |
|---|---|---|---|
| 0.1, -0.2 | 0.09821767270589422, -0.19643534541178845 | 0.10572094106282615, -0.2114418821256523 | 0.09814120906378053, -0.19628725759858093 |
| 0.3, 0.25 | 0.28468337750457867, 0.23723614792048225 | 0.307942679846033, 0.2566188998716942 | 0.28467451568786784, 0.23733271900002406 |
| -0.45, 0.35 | -0.40545619562641305, 0.3153548188205435 | -0.44153932075169844, 0.3434194716957654 | -0.4061166160762761, 0.31594006946310504 |
| 0.5, -0.5 | 0.430056080254682, -0.430056080254682 | 0.4708724169229424, -0.4708724169229424 | 0.42918480512957646, -0.4291090420752195 |
| -0.6, -0.4 | -0.5135021640114354, -0.3423347760076237 | -0.5625481516837417, -0.3750321011224945 | -0.5136192592303966, -0.34213961730935527 |
| 1.2, 0.9 | 0.7648910522970499, 0.5736682892227875 | 0.8593580569228232, 0.6445185426921174 | 0.7647249203346278, 0.5742439557902503 |
