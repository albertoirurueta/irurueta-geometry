# Implementation plan: interpolation of points, rotations, transformations and cameras (#153)

## Task summary

`irurueta-geometry-io` will evaluate animations of glTF, COLLADA and OpenUSD files, and applications need to move a camera
or an object between two poses. Today there is only `Quaternion.slerp`. Goal: interpolate points, vectors, rotations,
transformations and pinhole cameras between two values, and along keyframe tracks (step, linear, cubic Hermite and cubic
Bézier) built on the interpolators of `irurueta-numerical` 1.9.0-SNAPSHOT.

Source: GitHub issue #153
Base branch: develop
Evidence: text; target: pr

Decided by the user:
- **One evaluator per thread**: a track is immutable and shared; each thread calls `createEvaluator()` once. The evaluator
  owns the buffer and remembers the last segment.
- **Signs are aligned when a track is created, in every mode**: a rotation keyframe whose dot product with the previous one
  is negative is negated together with its tangents or control points. This differs from strict glTF only for cubic tracks
  with such consecutive keyframes. Document it.
- **The four irurueta dependencies are updated together** to the versions `irurueta-numerical` 1.9.0-SNAPSHOT was built with.

Choices made on the user's behalf (challenge them in review):
- **Three public classes in `com.irurueta.geometry`**: `GeometryInterpolator` (between two values), `KeyframeTrack<T>` with
  its nested `Evaluator<T>`, and `KeyframeType<T>` (constants that say how each type is stored). One generic track avoids
  repeating four factories for each of the eight types. They are in this package because writing a camera without creating
  objects needs package-private access.
- **Tangents and control points are packed `double[]`**, in the documented component order of each type, because the tangent
  of a transformation or a camera is not a transformation or a camera.
- **Tracks copy the keyframes into packed arrays** when they are created. Changing the original objects or arrays later has
  no effect.
- **No objects are created between two values when rotations are `Quaternion` and cameras are already decomposed.** Other
  rotations (`MatrixRotation3D`, `AxisRotation3D`) and cameras that are not decomposed are converted to temporary objects,
  without modifying the arguments. Tracks convert once, at creation, so evaluating them never creates objects.
- **The rotation of an interpolated transformation or camera is a `Quaternion`.**
- **Points at infinity, zero quaternions and cameras that cannot be decomposed or have their centre at infinity throw
  `IllegalArgumentException`**, as they have no linear or spherical interpolation.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). For each type, factor 0 gives the first value, 1 the second, and 0.5 the expected middle (for a camera: the centre halfway and the rotation halfway along the shortest arc)." | unit tests `GeometryInterpolatorTest` (`interpolate_when*`) | Task 2, Task 3 | text |
| 2 | "AC2 (R2, R3). Each mode is tested at keyframes, between them, out of range and with a single keyframe. Rotations between `q` and `-q` do not turn." | unit tests `KeyframeTrackTest`, for each mode | Task 5 | text |
| 3 | "AC3 (R4). Repeated evaluation allocates no memory, leaves the keyframes unchanged, and several threads give the same results as one." | unit tests with per-thread allocated bytes, and a test with several threads | Task 2.4, Task 3.4, Task 6 | text |
| 4 | "AC4 (R5). Invalid arguments throw `IllegalArgumentException`." | unit tests `*_throwsIllegalArgumentException` | Task 2.4, Task 3.4, Task 4.3, Task 5.6 | text |
| 5 | "AC5 (R6). `pom.xml` declares `irurueta-numerical` 1.9.0-SNAPSHOT, the keyframe tracks use its interpolators instead of new implementations, and all existing tests pass." | full unit suite and review of `KeyframeTrack` | Task 1, Task 5 | text |
| 6 | "AC-DOC. A documentation page and the changelog describe the utilities." | `/iru-update-docs` and the Antora build | Task 7 | none |

## Current code state

- **`pom.xml`** declares statistics 1.4.2, sorting 1.4.2, algebra 1.7.0 and numerical 1.8.0-SNAPSHOT. With the four new
  versions, the 9475 existing tests pass (checked in a separate clone, without the quality gates).
- **`com.irurueta.numerical.interpolation`** (1.9.0-SNAPSHOT): `StepKeyframeInterpolator(x, values, components)`,
  `LinearKeyframeInterpolator(x, values, components)`, `HermiteKeyframeInterpolator(x, values, inTangents, outTangents,
  components)` and `BezierKeyframeInterpolator(x, values, startControlX, startControlY, endControlX, endControlY,
  components)`, all `KeyframeInterpolator`. They are immutable, reference their arrays, hold the first and last values out of
  range, accept one keyframe, and reject with `IllegalArgumentException` null arrays, wrong lengths, times that do not
  increase and a `NaN` time. `interpolate(x, hint, double[] result, offset)` returns the segment it used. `KeyframeArray` and
  its two implementations are package-private there, so they cannot be used here.
- **Source of that version**: `irurueta-numerical-1.9.0-SNAPSHOT-sources.jar` in `~/.m2`. The older timestamped
  `...-20261224.143447-5-sources.jar` next to it does not have these classes.
- **`Quaternion`**: static `slerp` for `Quaternion`, `double[]` and `float[]` with offsets, without side effects or objects,
  through the shortest path. It throws for factors out of [0, 1] but accepts `NaN`. Components are (a, b, c, d), scalar first.
- **`EuclideanTransformation3D`** (`rotation`, `translation`) and its subclass `MetricTransformation3D` (`scale`) keep the
  references they are given. `setTranslation(x, y, z)` writes in place. `Rotation3D.create()` is a `Quaternion`.
- **`PinholeCamera`**: `internalMatrix` (3x4), and `intrinsicParameters`, `cameraRotation` and `cameraCenter`, which are null
  until `decompose()` or a setter. Its setters create objects and keep the references they are given, so several cameras
  often share the same intrinsic parameters. The matrix is `K [R | -R C]`.
- **Precedents**: `Transform4x4` (range checks, `double`/`float` overloads, class Javadoc) and the allocation tests of
  `QuaternionTest` and `Transform4x4Test` (`allocationBean()`, `WARM_UP_CALLS`, `MEASURED_CALLS`).
- **Working tree**: `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert,
  commit or edit them.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: members ordered by visibility, `final var`, package-private tests named
  `method_whenCondition_expectedResult`, private test helpers, no `volatile`, no `ThreadLocal` and no static buffers.
- Evaluation creates no objects: no arrays, boxing, lambdas or iterators.
- Validate every argument before writing anything. `NaN` factors and times are invalid.
- Class Javadoc states what can be shared between threads and what cannot.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run GeometryInterpolator tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"GeometryInterpolatorTest\"}) and report a compact summary"})`.
- Check private Javadoc with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Dependencies

Parallelizable: yes (single task)

- [x] **Task 1. Update the irurueta dependencies** _(java)_ — implemented in `pom.xml`; 9475 tests pass (no tests added), only the four new irurueta versions are resolved, no new Checkstyle/PMD/SpotBugs issues (CPD and Javadoc clean); overall coverage 95.84% line, 91.64% branch.
  - [x] Task 1.1. In `pom.xml`: `irurueta-numerical` 1.9.0-SNAPSHOT, `irurueta-algebra` 1.8.0-SNAPSHOT, `irurueta-sorting`
    1.5.0-SNAPSHOT and `irurueta-statistics` 1.5.0-SNAPSHOT.
  - [x] Task 1.2. Run the full unit suite and check with `mvn dependency:tree -Dincludes=com.irurueta` that only these
    versions are resolved. If a test fails, find out whether the cause is a dependency; do not loosen its tolerance to hide it.

### Group 2 — Interpolation between two values

Parallelizable: no — Task 3 adds overloads to the class and test that Task 2 creates

- [x] **Task 2. Add `GeometryInterpolator` for points, vectors, rotations and transformations** _(java)_ — tests in `GeometryInterpolatorTest` (`GeometryInterpolator`: 99.4% line, 90.2% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs/Javadoc issues.
  - [x] Task 2.1. Create `src/main/java/com/irurueta/geometry/GeometryInterpolator.java`: public final class, documented
    private constructor, static methods. Points and vectors use `(1 - t) * a + t * b`, which is exact at 0 and 1:

    ```java
    public static void interpolate(Point2D a, Point2D b, double t, Point2D result)
    public static void interpolate(Point3D a, Point3D b, double t, Point3D result)
    public static void interpolate(double[] a, double[] b, double t, double[] result) // same lengths
    public static void interpolate(double[] a, int aOffset, double[] b, int bOffset, int count, double t,
                                   double[] result, int resultOffset)
    // the same two for float[], computed in double
    public static void interpolate(Quaternion a, Quaternion b, double t, Quaternion result)
    ```

    Points are interpolated in inhomogeneous coordinates, for any class of point and of result. `isAtInfinity()` points
    throw. `result` can be an argument; array ranges must be the same or not overlap. Quaternions delegate to
    `Quaternion.slerp`, after rejecting `NaN` factors and quaternions whose norm is zero or not finite.
  - [x] Task 2.2. Transformations:

    ```java
    public static void interpolate(EuclideanTransformation3D a, EuclideanTransformation3D b, double t,
                                   EuclideanTransformation3D result)
    ```

    `MetricTransformation3D` is a subclass, so this method also covers it: the scale is interpolated when the three are
    metric, and `IllegalArgumentException` is thrown when only some are, so that a scale is never lost silently. Add a
    `MetricTransformation3D` overload that delegates, for clarity.
  - [x] Task 2.3. Write the result: translation with `setTranslation(x, y, z)`. The rotation is written in place when it is a
    `Quaternion` that is not the instance used by `a` or `b`; otherwise a new `Quaternion` is set once in `result`, so later
    calls create nothing. When `result` is itself `a` or `b`, write in place. Read both arguments before writing. Document
    that `result` must not share its rotation or translation array with other objects.
  - [x] Task 2.4. Create `src/test/java/com/irurueta/geometry/GeometryInterpolatorTest.java`:
    - AC1 for each type; homogeneous, inhomogeneous and mixed points; the three classes of rotation.
    - Rotation halfway: the angle to both ends is half of the angle between them; `q` and `-q` do not turn.
    - Arguments unchanged; `result` equal to an argument; a rotation instance shared by `a` and `result` is not modified.
    - AC4: factor below 0, above 1 and `NaN`; wrong lengths, offsets and counts; points at infinity; zero quaternion;
      Euclidean mixed with metric. The result is not modified.
    - No memory allocated in repeated calls with `Quaternion` rotations, for every overload.
- [x] **Task 3. Interpolate pinhole cameras** _(java)_ — tests in `GeometryInterpolatorTest` and `PinholeCameraTest` (`PinholeCamera`: 95.5% line, 88.4% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs/Javadoc issues. Deviation: cached parameters that no longer match the camera matrix (as after `rotate` or `setIntrinsicParameters`) are ignored and a copy is decomposed.
  - [x] Task 3.1. In `PinholeCamera`, add a package-private method that sets every parameter without creating objects after the
    first call:

    ```java
    void setParameters(double horizontalFocalLength, double verticalFocalLength, double horizontalPrincipalPoint,
                       double verticalPrincipalPoint, double skewness, double a, double b, double c, double d,
                       double centerX, double centerY, double centerZ)
    ```

    It writes `K [R | -R C]` in the elements of `internalMatrix` and clears `normalized` and `cameraSignFixed`. The cached
    parameters become three private `transient` instances owned by this camera (`PinholeCameraIntrinsicParameters`,
    `Quaternion`, `InhomogeneousPoint3D`), created on first use. Instances received by setters are never written, because
    users share them between cameras. `internalMatrix` can also be shared with the caller of `setInternalMatrix`: replace it
    by an own one when it is not the one owned.
  - [x] Task 3.2. Add to `GeometryInterpolator`:

    ```java
    public static void interpolate(PinholeCamera a, PinholeCamera b, double t, PinholeCamera result)
    ```

    Linear centre, slerp rotation, and linear focal lengths, principal point and skewness. A camera without cached
    parameters is copied and the copy is decomposed. `CameraException` and centres or parameters that are not finite become
    `IllegalArgumentException`.
  - [x] Task 3.3. Javadoc: the result has positive sign (`+K [R | -R C]`) whatever the sign of the arguments, its parameters are
    available without calling `decompose()`, and they are overwritten by the next call.
  - [x] Task 3.4. Tests:
    - AC1: centre halfway, rotation halfway along the shortest arc, intrinsic parameters halfway.
    - The matrix of the result is the one of `new PinholeCamera(k, r, c)` with the interpolated parameters, and points
      project to the same place; decomposing a copy gives the cached parameters.
    - Cameras not decomposed, normalized, multiplied by a negative number, and with each class of rotation. Arguments are
      unchanged, bit for bit, and are still not decomposed.
    - Cameras that share the instance of intrinsic parameters, rotation or centre with `result` are not modified.
    - `result` equal to an argument; affine cameras and invalid factors throw; no memory allocated with decomposed cameras.
    - `PinholeCameraTest`: `setParameters`, followed by `copy()`, serialization and the public setters.

### Group 3 — Keyframe tracks

Parallelizable: no — Task 5 uses the types of Task 4, and Task 6 checks both

- [x] **Task 4. Add `KeyframeType<T>`** _(java)_
  - [x] Task 4.1. Create `src/main/java/com/irurueta/geometry/KeyframeType.java`: public abstract class with a package-private
    constructor, so that it cannot be extended outside. It is immutable and has the number of components
    (`getNumberOfComponents()`), the position of the rotation (package-private, -1 if there is none), and package-private
    `read(T value, double[] result, int offset)` and `write(double[] values, int offset, T result)`. Write reuses the
    methods of Tasks 2 and 3; extract shared package-private helpers instead of repeating code.
  - [x] Task 4.2. Constants and factories, with the component order in the Javadoc of each one:
    - `POINT_2D` (x, y), `POINT_3D` (x, y, z).
    - `vector(int length)` for `double[]` and `floatVector(int length)` for `float[]`.
    - `QUATERNION` (a, b, c, d), scalar first (glTF stores it last).
    - `EUCLIDEAN_TRANSFORMATION_3D`: translation (3), rotation (4).
    - `METRIC_TRANSFORMATION_3D`: translation (3), rotation (4), scale (1).
    - `PINHOLE_CAMERA`: centre (3), rotation (4), horizontal and vertical focal length, horizontal and vertical principal
      point, skewness (5).
  - [x] Task 4.3. `KeyframeTypeTest`: components and order of each type; reading and writing give the same value; reading does
    not modify the value; wrong lengths, null values, points at infinity, zero quaternions, a metric transformation given to
    the Euclidean type, and vectors of length below 1 throw.
- [x] **Task 5. Add `KeyframeTrack<T>`** _(java)_
  - [x] Task 5.1. Create `src/main/java/com/irurueta/geometry/KeyframeTrack.java`: public final immutable class with a private
    constructor and these factories, each one with `List<T> values` and with packed `double[] values`:

    ```java
    public static <T> KeyframeTrack<T> step(KeyframeType<T> type, double[] times, List<T> values)
    public static <T> KeyframeTrack<T> linear(KeyframeType<T> type, double[] times, List<T> values)
    public static <T> KeyframeTrack<T> hermite(KeyframeType<T> type, double[] times, List<T> values,
                                               double[] inTangents, double[] outTangents)
    public static <T> KeyframeTrack<T> bezier(KeyframeType<T> type, double[] times, List<T> values,
                                              double[] startControlTimes, double[] startControlValues,
                                              double[] endControlTimes, double[] endControlValues)
    ```

    Tangents are per keyframe and component. Control points are per segment, with times shared by the components (one per
    segment) or one per component, as in `BezierKeyframeInterpolator`. Getters: type, number of keyframes, first and last
    time. All arrays are copied. Lengths are checked before use, including products that overflow `int`.
  - [x] Task 5.2. Each factory creates the `KeyframeInterpolator` of its mode over all the components. No mode is implemented
    here (AC5).
  - [x] Task 5.3. When the type has a rotation, align signs before creating the interpolator: if the dot product with the
    previous keyframe, already aligned, is negative, negate the rotation of the keyframe, its in and out tangents (Hermite),
    and the values of the end control point of the previous segment and the start control point of the next one (Bézier).
    Control times are never negated. Check packed rotations as in Task 2.1.
  - [x] Task 5.4. Nested `public static final class Evaluator<T>`, created by `createEvaluator()`, with
    `void evaluate(double time, T result)`:
    - Interpolate into the own buffer using the last segment as hint, and keep the returned one.
    - Linear mode with a rotation: replace the rotation of the buffer by `Quaternion.slerp` on the packed keyframes of the
      returned segment, with `t = (time - times[k]) / (times[k + 1] - times[k])` limited to [0, 1]. With one keyframe,
      only normalise.
    - Other modes: normalise the rotation. If a cubic curve gives a rotation whose norm is zero, use the first keyframe of
      the segment.
    - Write to `result` with the type.
  - [x] Task 5.5. Javadoc: the track can be shared by any number of threads, an evaluator belongs to one thread; sign alignment
    and how it differs from glTF; tangents of glTF are per unit of time; time out of range holds the end values; `result` is
    reused in the next call.
  - [x] Task 5.6. Create `src/test/java/com/irurueta/geometry/KeyframeTrackTest.java`:
    - AC2, for each mode and type: at each keyframe, between them, before the first, after the last, at infinite times, and
      with a single keyframe.
    - Linear: same result as `GeometryInterpolator` in each segment. Hermite: against the formula of glTF 2.0 written in the
      test, normalised for rotations. Bézier: against points of the curve obtained from its parameter, with shared times
      and times per component.
    - `q` followed by `-q` does not turn, in every mode, with zero tangents and control points at the keyframes. A track with
      a keyframe, its tangents and control points negated gives the same rotations as the original.
    - Same results for increasing, decreasing and random times, so the hint has no effect.
    - Changing the lists, objects and arrays after creation has no effect.
    - AC4: null arguments, empty tracks, wrong lengths of values, tangents and control points, times that are repeated,
      decreasing or not finite, `NaN` time, and a result of the wrong length.
- [x] **Task 6. Check allocations, threads and quality** _(java)_
  - [x] Task 6.1. Allocation tests of `Evaluator.evaluate` for each mode and type, with the technique of `Transform4x4Test`,
    after one first call with each result. Rotations of the keyframes in the three classes, cameras not decomposed.
  - [x] Task 6.2. The original keyframes are unchanged, bit for bit, after creating and evaluating a track.
  - [x] Task 6.3. Several threads with their own evaluator and result over the same track get the same values, bit for bit, as
    one thread.
  - [x] Task 6.4. Full unit suite and quality gates. Fix new Checkstyle, PMD, CPD and SpotBugs issues in the code; add
    to `cpd-exclusions.txt` only the duplication between `double[]` and `float[]` overloads, with its reason.

### Group 4 — Documentation

Parallelizable: yes (single task)

- [x] **Task 7. Document the utilities (AC-DOC)** — documentation only (no tests or coverage change): `CHANGELOG.md`, new `interpolation.adoc`, links in `nav.adoc`, `index.adoc`, `rotations.adoc`, `transformations.adoc`, `pinhole-camera.adoc`, `whats-new.adoc` and `reference.adoc`. Both examples compiled and ran; Antora build and Pagefind index without errors or warnings; `docs/package-lock.json` unchanged.
  - [x] Task 7.1. `CHANGELOG.md`, `[Unreleased]`: the new classes in `Added`, and the four dependency versions in `Changed`,
    saying that final versions are needed before the next release. Reference #153.
  - [x] Task 7.2. Run `/iru-update-docs` (target: antora): new page `docs/modules/ROOT/pages/interpolation.adoc`, linked from
    `nav.adoc` (after `transform-arrays.adoc`), `index.adoc`, and the related pages of `rotations.adoc`,
    `transformations.adoc` and `pinhole-camera.adoc`. Content: what is interpolated and how for each type, table of
    component orders, the four modes with their formulas, sign alignment and its difference from glTF, times out of range,
    threads and evaluators, when objects are created, errors, and two examples (a camera between two poses and a track
    evaluated on each frame). Add the entry to `whats-new.adoc` (Unreleased) and any new specification to `reference.adoc`.
  - [x] Task 7.3. Compile and run the examples, and build the site without errors or warnings. Do not commit changes to
    `docs/package-lock.json`.
