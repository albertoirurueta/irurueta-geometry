# Implementation plan: Copyable entities (#36)

## Task summary

Add the generic interface `com.irurueta.geometry.Copyable<T>` (`copy()`, `copyFrom(T)`, `copyTo(T)`), implement it in
every mutable entity of the library (points, lines, planes, conics, quadrics, figures, boxes, rotations, transformations,
cameras, accuracies and lens distortions), and add a public copy constructor to every concrete entity except
`InverseDistortion`. Copies are deep and exact. The issue holds the full contract (R1-R8), the tables of classes and the
special cases: read it (`gh issue view 36`) before starting any task.

Source: GitHub issue #36
Base branch: develop
Evidence: none

Decisions:

- **One implementation per hierarchy, at its root** (e.g. `Transformation2D implements Copyable<Transformation2D>`), since
  Java forbids implementing the same generic interface twice with different arguments. Concrete classes override `copy()`
  with a covariant return type. Checked with a compiled prototype, including `Box<P>`, `BoxNode<P>` and the
  `Quaternion.copyTo(Quaternion)` overload.
- **Single list of fields**: `copyFrom` copies the fields, the copy constructor calls `copyFrom`, and `copy()` returns
  `new X(this)`. `copyTo` is implemented once in each root as `result.copyFrom(this)`.
- **Same concrete class check** inline at the start of `copyFrom` (`other.getClass() != getClass()` throws
  `IllegalArgumentException`), before any field is modified. `other.getClass()` gives the `NullPointerException` for `null`.
- **New abstract methods in public abstract classes and in `Point`** break external subclasses. The issue allows it
  explicitly. No other public API is changed or removed.
- **No dependency change is needed**: `Matrix` of irurueta-algebra has a copy constructor, which is reused.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. `Copyable` exists in `com.irurueta.geometry` with the three methods, and its Javadoc documents the contract R1-R8." | Javadoc build; manual: read the Javadoc against R1-R8 | Task 1 | text |
| 2 | "AC2. Every class in the tables of section 4 implements it, directly or through its root, and `copy()` of each concrete class returns that same class as its declared return type." | unit test `CopyableEntitiesTest` (reflection) | Task 2 to Task 16 | text |
| 3 | "AC3. For each concrete class, tests check that `copy()`, `copyFrom()` and `copyTo()` give a different instance with equal state, including flags and cached values." | unit tests of each class | Task 2 to Task 15 | text |
| 4 | "AC4. For each class with nested mutable state, tests check that modifying the source after copying does not modify the copy, and vice versa, and that the nested objects that the destination held before `copyFrom` are not modified." | unit tests of each composite class | Task 2, Task 4, Task 7 to Task 15 | text |
| 5 | "AC5. Copying through a reference of the base type keeps the concrete type, also for nested entities" | unit tests | Task 2, Task 4, Task 10, Task 12, Task 13, Task 14 | text |
| 6 | "AC6. Tests cover `IllegalArgumentException` for different concrete classes (...) with the destination unmodified, `NullPointerException` for `null`, and copying an instance into itself." | unit tests | Task 2 to Task 15 | text |
| 7 | "AC7. Tests cover the special cases: triangulated and not triangulated polygons, boxes with `null` corners, cameras with and without cached decomposition, accuracies without covariance, and `RadialDistortion` without parameters or center." | unit tests | Task 8, Task 11, Task 12, Task 14, Task 15 | text |
| 8 | "AC8. `Quaternion.copyTo(Quaternion)` and both `clone()` methods keep their behavior and their existing tests pass." | unit tests `QuaternionTest`, `PinholeCameraIntrinsicParametersTest` | Task 4, Task 7 | text |
| 9 | "AC9. Every concrete class of section 4 except `InverseDistortion` has a public copy constructor. Tests check that it gives the same result as `copy()`, that it is a deep copy, and that it throws `NullPointerException` for `null` (except `AxisRotation3D`)." | unit tests of each class and `CopyableEntitiesTest` | Task 2 to Task 16 | text |
| 10 | "AC10. Tests check that the existing conversion constructors (points, rotations) keep their behavior, that `new InverseDistortion(inverseDistortion)` still wraps its argument, and that the copy constructor of `MetricTransformation2D/3D` keeps the scale." | unit tests | Task 2, Task 4, Task 13, Task 14 | text |
| 11 | "AC11. `mvn clean install` passes, with no new violations of Checkstyle, PMD, CPD or SpotBugs, and no Javadoc warnings (`mvn javadoc:javadoc -Dshow=private` too)." | Maven build | Task 17 | text |
| 12 | "AC-DOC. The documentation site explains how to copy entities (...) and links to it from the pages of the geometric entities, and `CHANGELOG.md` and `whats-new.adoc` describe the new feature and the compatibility notes of section 7." | `/iru-update-docs`, `/iru-build-docs` | Task 18 | none |

## Current code state

Paths are relative to `src/main/java/com/irurueta/geometry/`. Tests mirror them under `src/test/java/com/irurueta/geometry/`.

- **Copy support today**: `Quaternion` (`clone()`, `copyTo(Quaternion)`, `fromQuaternion`) and
  `PinholeCameraIntrinsicParameters` (`clone()`). Same-class copy constructors exist in `Rotation2D`, `AxisRotation3D`
  (accepts `null`: identity), `MatrixRotation3D`, `Quaternion` and `PinholeCameraIntrinsicParameters`.
- **Points** have conversion constructors (`HomogeneousPoint2D(Point2D)`...), whose `setCoordinates` resets `normalized`.
  `InhomogeneousPointND.coordinates` is `final`, and the class has constructors for `PointND`, `Point<?>` and `double...`.
- **Composite entities store the references they receive** (`Circle.setCenter`, `Box`, triangles, `setRotation`, `setT`,
  `PinholeCamera.setInternalMatrix`...). This does not change.
- **Protected or private state in base classes**: `BaseConic` (a-f, `normalized`), `BaseQuadric` (a-j, `normalized`),
  `EuclideanTransformation2D/3D` (rotation, translation; extended by `MetricTransformation2D/3D`, which add `scale`),
  `Accuracy` (factor, confidence, `sqrtSingularValues`, `u`, covariance and min/max/avg), `NormalizedDistortion` (`kind`
  final, `parameters`).
- **`Polygon2D/3D`**: `triangulate()` builds triangles with the *same vertex instances* as the polygon.
- **`KDTree.BoxNode<P> extends Box<P>`**: `setLo`, `setHi` and `setBounds` throw, and `mom`, `ptLo` and `ptHi` are final.
- **Distortions**: `RationalDistortion` caches k1-k6, p1, p2; `KannalaBrandtDistortion` caches k1-k4 and `maxAngle`;
  `RadialDistortion` extends `Distortion` directly and holds center, `kParams`, focal lengths, skew and `kInv`.
  `InverseDistortion.distortion` is final, and its constructor accepts another `InverseDistortion`, which it wraps.
- **Quality gates**: the PMD rule `ConstructorCallsOverridableMethod` is disabled. SpotBugs does not report the existing
  overridable call in the constructor of `NormalizedDistortion`. `cpd-exclusions.txt` matches *exact sets* of classes, so new
  mirrored code can need new lines.
- **Tests affected by compilation**: `NormalizedDistortionTest` has two subclasses (`ScaleDistortion`,
  `VariableDistortion`) that need `copy()`, and `RadialDistortionTest` calls `new RadialDistortion(null)`, which becomes
  ambiguous.
- **Precedent**: `.archive/implementation_plan_81.md` (conversions of the same transformations, also without aliasing).

## Implementation steps

Rules for every task:

- Pattern of a concrete class:
  ```java
  /** Copy constructor... @throws NullPointerException if provided circle is null. */
  public Circle(final Circle circle) {
      copyFrom(circle);
  }

  @Override
  public Circle copy() {
      return new Circle(this);
  }

  @Override
  public void copyFrom(final Circle other) {
      if (other.getClass() != getClass()) {
          throw new IllegalArgumentException("...");
      }
      center = other.center != null ? other.center.copy() : null;
      radius = other.radius;
  }
  ```
- Copy fields directly, never through setters that validate, decompose or recompute. Assign *new* nested objects; never
  write into the ones the destination holds. Copy matrices with `new Matrix(m)` and arrays with `clone()`. Keep `null` as `null`.
- Subclasses that add state call `super.copyFrom(other)` first (it does the class check), then copy their own fields. Their
  copy constructors call `super()` (or `this()`) and then `copyFrom(other)`, never `super(other)`.
- Tests of each concrete class, added to its existing test class with names `method_whenCondition_expectedResult`:
  `copy`, `copyFrom`, `copyTo` and the constructor give equal state (flags and cached values included) in a different
  instance; independence in both directions; previous nested objects of the destination unmodified; different concrete class
  throws `IllegalArgumentException` and leaves the destination unmodified; `null` throws `NullPointerException`; copy into
  itself has no effect.
- Follow `CLAUDE.md`: member order by visibility, `final var`, full Javadoc. No `volatile`.
- Tasks of the same group share the source tree: a compilation error in a class of another task is not a failure of this one.
- Run the tests of each group with the `iru-gate-runner` agent and the `iru-java-test` skill, scoped to the classes touched.

### Group 1 — Interface (Parallelizable: yes)

- [x] **Task 1. Add the `Copyable` interface** _(java)_ — Copyable.java and package-info.java; interface only, no tests; build and quality gates pass.
  - [x] Task 1.1. Create `Copyable.java`: `public interface Copyable<T extends Copyable<T>>` with `T copy()`,
    `void copyFrom(T other)` and `void copyTo(T result)`, without default methods.
  - [x] Task 1.2. Document R1-R8 of the issue in its Javadoc, including the rule for hierarchies, how subclasses outside the
    library must implement it, and that instances are not thread-safe.
  - [x] Task 1.3. Mention the interface in `package-info.java`.

### Group 2 — Entities that only depend on the interface (Parallelizable: yes)

- [x] **Task 2. Points** _(java)_ — implemented, tests added in the five point test classes; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 2.1. `Point<P extends Point<P>>` extends `Serializable, Copyable<P>`. Implement `copyTo` in `Point2D`, `Point3D` and
    `PointND`.
  - [x] Task 2.2. Implement `copy()`, `copyFrom` and the same-class constructor in `HomogeneousPoint2D`, `HomogeneousPoint3D`
    (both keep `normalized`), `InhomogeneousPoint2D` and `InhomogeneousPoint3D`. Keep the conversion constructors.
  - [x] Task 2.3. `InhomogeneousPointND`: the constructor assigns `point.coordinates.clone()` directly; `copyFrom` throws
    `IllegalArgumentException` when dimensions differ and copies the values into its own private array.
  - [x] Task 2.4. Tests in the five concrete test classes, including that the conversion constructors still reset
    `normalized` and that copying through `Point2D`/`Point3D`/`PointND` references keeps the concrete type.
- [x] **Task 3. `Line2D` and `Plane`** _(java)_ — implemented, tests added; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 3.1. Implement `Copyable` and the copy constructor in both, keeping `normalized`. Tests in `Line2DTest` and
    `PlaneTest`.
- [x] **Task 4. Rotations** _(java)_ — implemented, tests added in Rotation2DTest, AxisRotation3DTest, MatrixRotation3DTest, QuaternionTest; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 4.1. `Rotation2D implements Copyable<Rotation2D>`; its copy constructor exists and is kept.
  - [x] Task 4.2. `Rotation3D implements Copyable<Rotation3D>` with `copyTo`. Implement `copy()` and `copyFrom(Rotation3D)` in
    `AxisRotation3D`, `MatrixRotation3D` and `Quaternion` (all fields, `normalized` included). In `MatrixRotation3D` assign a
    new `Matrix`, do not write into the current one.
  - [x] Task 4.3. Keep `Quaternion.copyTo(Quaternion)`, `Quaternion.clone()` and the existing copy constructors, including
    `new AxisRotation3D((AxisRotation3D) null)` as identity.
  - [x] Task 4.4. Tests in the four test classes: both `copyTo` overloads of `Quaternion` give the same result, different
    rotation types are rejected, and the conversion constructors from `Rotation3D` still work.
- [x] **Task 5. `AffineParameters2D` and `AffineParameters3D`** _(java)_ — implemented, tests added; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 5.1. Implement `Copyable` and the copy constructor in both, with tests.
- [x] **Task 6. Conics and quadrics** _(java)_ — implemented, tests added; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 6.1. `BaseConic implements Copyable<BaseConic>` and `BaseQuadric implements Copyable<BaseQuadric>`: `copyFrom` (class
    check, coefficients and `normalized`) and `copyTo` — BaseConic.java, BaseQuadric.java; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 6.2. `copy()` and copy constructor in `Conic`, `DualConic`, `Quadric` and `DualQuadric`. Tests in the four test
    classes, including a conic copied from a dual conic (rejected).
- [x] **Task 7. `PinholeCameraIntrinsicParameters`** _(java)_ — implemented, tests added; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 7.1. Implement `Copyable`, keeping the existing copy constructor and `clone()`. Tests.
- [x] **Task 8. Accuracies** _(java)_ — implemented, tests added; group validated (mvn clean install passes, line coverage 81-100%, no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues).
  - [x] Task 8.1. `Accuracy implements Copyable<Accuracy>`: `copyFrom` copies the factor, the confidence, the covariance, `u`, the
    array of singular values and min/max/avg, without running the SVD. `copyTo`.
  - [x] Task 8.2. `copy()` and copy constructor in `Accuracy2D` and `Accuracy3D`. Tests with and without covariance.

### Group 3 — Entities made of other entities (Parallelizable: yes)

- [x] **Task 9. `Line3D`** _(java)_ — implemented, tests added; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 9.1. Implement `Copyable` and the copy constructor copying both planes, without `setPlanes`. Tests in `Line3DTest`. — `Line3D.java`, `Line3DTest.java`; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
- [x] **Task 10. Circle, ellipse, sphere, ellipsoid and rectangle** _(java)_ — implemented, tests added in the five test classes; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 10.1. Implement `Copyable` and the copy constructor in `Circle`, `Ellipse`, `Sphere`, `Ellipsoid` (center, array of
    lengths and rotation) and `Rectangle` (both corners).
  - [x] Task 10.2. Tests in the five test classes with homogeneous and inhomogeneous points, and with each type of rotation in
    `Ellipsoid`.
- [x] **Task 11. Triangles and polygons** _(java)_ — implemented in Triangle2D/3D and Polygon2D/3D, tests added in their test classes; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 11.1. Implement `Copyable` and the copy constructor in `Triangle2D` and `Triangle3D`.
  - [x] Task 11.2. Implement them in `Polygon2D` and `Polygon3D`: new `ArrayList` of copied vertices, triangulator method,
    `triangulated` and the cached triangles. Build the triangles of the copy with the copied vertices, using an
    `IdentityHashMap` from source to copied vertex (a triangle vertex that is not in the list is copied once too). Build
    everything in local variables first, so that copying into itself works.
  - [x] Task 11.3. Tests: polygon not triangulated, polygon triangulated (the vertices of the triangles of the copy are the same
    instances as the vertices of the copy, and none belongs to the source), and triangulator method kept.
- [x] **Task 12. Boxes** _(java)_ — implemented, tests added; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 12.1. `Box<P> implements Copyable<Box<P>>`: `copyFrom` (class check, fields `lo` and `hi` assigned directly, `null`
    kept) and `copyTo`. `copy()` and copy constructor in `Box2D`, `Box3D` and `BoxND`.
  - [x] Task 12.2. `KDTree.BoxNode`: `BoxNode<P> copy()`, copy constructor and `copyFrom` with its five indices, which stop being
    `final`. `KDTree` itself does not change.
  - [x] Task 12.3. Tests in `Box2DTest`, `Box3DTest` and `BoxNDTest` (including `null` corners), and of `BoxNode` in `KDTree2DTest`.
- [x] **Task 13. Transformations** _(java)_ — implemented, tests added in the eight transformation test classes; Task 13.4 done: `copyRotation()` now returns `rotation.copy()` (the old combination kept the rotation type too, so type and existing tests are preserved, and the copy is exact); validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 13.1. `Transformation2D implements Copyable<Transformation2D>` and `Transformation3D implements
    Copyable<Transformation3D>`, with `copyTo`.
  - [x] Task 13.2. `copy()`, `copyFrom` and copy constructor in `ProjectiveTransformation2D/3D` (matrix and `normalized`),
    `AffineTransformation2D/3D` (matrix and translation) and `EuclideanTransformation2D/3D` (rotation and translation).
  - [x] Task 13.3. `MetricTransformation2D/3D`: override `copy()` and `copyFrom` (call super, then `scale`); the copy constructor
    calls `super()` and then `copyFrom`.
  - [x] Task 13.4. Evaluate replacing `EuclideanTransformation3D.copyRotation()` (combination with an identity rotation) with
    `rotation.copy()`. Do it only if the existing tests and the documented rotation type of the result are preserved;
    otherwise leave it and say so in the task note.
  - [x] Task 13.5. Tests in the eight test classes, including Euclidean and metric in both directions (rejected, destination
    unmodified), the scale kept by the metric copy constructor, and the rotation type kept in 3D.
- [x] **Task 14. Lens distortions** _(java)_ — implemented, tests added in the nine distortion test classes; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 14.1. `Distortion implements Copyable<Distortion>` with `copyTo`. `NormalizedDistortion.copyFrom`: class check, also
    reject a different `kind`, and a clone of `parameters`.
  - [x] Task 14.2. `copy()` and copy constructor (`this()` and then `copyFrom`) in `BrownConradyDistortion`, `RationalDistortion`,
    `KannalaBrandtDistortion`, `FieldOfViewDistortion`, `ThinPrismFisheyeDistortion` and `DivisionDistortion`. `RationalDistortion`
    and `KannalaBrandtDistortion` override `copyFrom` for their cached fields, `maxAngle` included.
  - [x] Task 14.3. `RadialDistortion`: `copy()`, copy constructor and `copyFrom` (center, `kParams`, focal lengths, skew and `kInv`).
  - [x] Task 14.4. `InverseDistortion`: the field stops being `final`; `copy()` returns `new InverseDistortion(distortion.copy())` and
    `copyFrom` assigns `other.distortion.copy()`. **No copy constructor**; explain why in the class Javadoc.
  - [x] Task 14.5. Implement `copy()` in `ScaleDistortion` and `VariableDistortion` of `NormalizedDistortionTest`, and cast the
    `null` of `new RadialDistortion(null)` in `RadialDistortionTest` to `double[]`.
  - [x] Task 14.6. Tests in the test class of each model: the copy distorts and un-distorts exactly like the source; a radial
    distortion without parameters or center; `new InverseDistortion(inverseDistortion)` still inverts twice.
- [x] **Task 15. `Camera` and `PinholeCamera`** _(java)_ — implemented, tests added; validated: mvn clean install and javadoc -Dshow=private clean, coverage of touched classes 92-100% lines.
  - [x] Task 15.1. `Camera implements Copyable<Camera>` with `copyTo`. In `PinholeCamera`: `copy()`, copy constructor and `copyFrom`
    with the matrix, both flags, and the cached intrinsic parameters, rotation and center (`null` when not available).
  - [x] Task 15.2. Tests in `PinholeCameraTest`: camera without decomposition, decomposed, normalized and with its sign fixed.

### Group 4 — Last entity and checks of the whole set (Parallelizable: yes)

- [x] **Task 16. `DistortedPinholeCamera` and `CopyableEntitiesTest`** _(java)_ — implemented; tests in DistortedPinholeCameraTest and new CopyableEntitiesTest (DistortedPinholeCamera 98% lines, 100% branches); no new Checkstyle, PMD, CPD, SpotBugs or Javadoc issues.
  - [x] Task 16.1. `distortion/DistortedPinholeCamera.java`: `Copyable<DistortedPinholeCamera>`, copy constructor copying camera and
    distortion. Tests in `DistortedPinholeCameraTest`, with a wrapped `InverseDistortion` too.
  - [x] Task 16.2. Create `CopyableEntitiesTest`: a parameterized test over the list of all the concrete classes of section 4 of the
    issue checks by reflection that each one implements `Copyable`, declares `copy()` with its own class as return type, and
    has a public constructor whose only parameter is its own class. `InverseDistortion` must not have it.

### Group 5 — Quality gates (Parallelizable: yes)

- [x] **Task 17. Whole build** _(java)_ — mvn clean install passes (8521 tests, 0 failures; Checkstyle 0, PMD 0, CPD 0, SpotBugs 0); javadoc -Dshow=private without warnings; no exclusion changes needed.
  - [x] Task 17.1. Run `mvn clean install` and `mvn javadoc:javadoc -Dshow=private`. Fix every violation.
  - [x] Task 17.2. For duplications reported by CPD, share code where reasonable; otherwise add or update the exact sets of
    classes in `cpd-exclusions.txt`, which already documents why 2D and 3D classes mirror each other. If SpotBugs reports the
    overridable call in copy constructors, add a justified exclusion to `spotbugs-exclude.xml`.
  - [x] Task 17.3. Restore `src/main/resources/com/irurueta/geometry/build-info.properties` with `git checkout`.

### Group 6 — Documentation (Parallelizable: yes)

- [x] **Task 18. Documentation and changelog**
  - [x] Task 18.1. Run `/iru-update-docs`: new Antora page `docs/modules/ROOT/pages/copying-entities.adoc` (contract, copy
    constructors, example through a base type, difference with conversions, the `InverseDistortion` exception, how external
    subclasses implement it), added to `nav.adoc` under "Geometric entities".
  - [x] Task 18.2. Link it from `index.adoc`, `points-lines-planes.adoc`, `conics-quadrics.adoc`, `triangles-polygons.adoc`,
    `boxes-kdtrees.adoc`, `rotations.adoc`, `transformations.adoc`, `pinhole-camera.adoc`, `distorted-pinhole-camera.adoc` and
    `lens-distortion.adoc`.
  - [x] Task 18.3. `CHANGELOG.md` ("Unreleased") and `whats-new.adoc`: the new feature, and the compatibility notes: external
    subclasses must implement the new methods, a literal `null` can become ambiguous in one-argument constructors, and classes
    without `serialVersionUID` cannot read instances serialized with previous versions.
  - [x] Task 18.4. Build the site with `/iru-build-docs` without warnings.
