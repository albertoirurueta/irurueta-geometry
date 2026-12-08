# Implementation Plan

## Task summary

Add a public **N-dimensional point** plus **`BoxND`** and **`KDTreeND`** built on it, so that boxes and k-d trees can be
used for data of any dimension `d ≥ 1` (feature vectors, colour spaces, pose parameters, …). The existing 2D/3D classes
(`Point2D`/`Point3D`, `Box2D`/`Box3D`, `KDTree2D`/`KDTree3D`) and the public/protected API of `Point`, `Box` and `KDTree`
stay unchanged; every change to a base class is additive. This is the prerequisite of issue #84 (Delaunay/Voronoi in any
number of dimensions), which needs `KDTree<P>` for nearest-site queries and `Box<P>` for clipping.

Source: GitHub issue #85
Base branch: develop

Choices made with the user:
- **Abstract `PointND` + concrete `InhomogeneousPointND`**, mirroring `Point2D`/`InhomogeneousPoint2D`. `BoxND` and
  `KDTreeND` are typed on `PointND`. Homogeneous N-D points stay out of scope.
- **KDTree pitfall fixed with option (a)**: a new protected constructor
  `KDTree(Collection<P> pts, Class<P> clazz, int dimensions)` stores the dimension in a base-class field before the tree
  is built; `KDTree2D`/`KDTree3D` keep using the existing constructor and their constant `getDimensions()`.
- **All optional extras included**: `BoxND.contains(PointND)` and `BoxND.getVolume()` (only on `BoxND`, not on `Box`),
  `PointND.isFinite()`, and arithmetic helpers on `PointND` (dot product, add, subtract, scale).

Choices made on the user's behalf (challenge them in review):
- Invalid indices and dimension mismatches throw `IllegalArgumentException`, consistent with
  `Point2D.getInhomogeneousCoordinate` (not `IndexOutOfBoundsException`).
- Query-point dimension checks in `KDTreeND` go through a new **protected no-op hook** `validateQueryPoint(P)` in `KDTree`,
  called at the entry of every point-taking query. `KDTree2D`/`KDTree3D` inherit the no-op (no behaviour change), and it
  avoids duplicating every query method in `KDTreeND` (CPD would flag it).
- `KDTreeND` validates its collection (non-empty, one common dimension) in a static helper evaluated in the `super(...)`
  argument list, because Java 21 allows no statements before `super(...)` and the base constructor builds the tree.
- No new dependency and no linear algebra needed; nothing is missing from `irurueta-algebra`/`irurueta-numerical`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Public N-dimensional point class implementing `Point`, with validation, distances, equality and serialization." | Task 1 |
| 2 | "`BoxND` and `KDTreeND` usable for any dimension ≥ 1 (`KDTreeND` with at least `MIN_PTS` points), with dimension checks." | Task 3, Task 4 |
| 3 | "The `KDTree` construction-time `getDimensions()` pitfall is resolved without breaking the existing API." | Task 2, Task 4 |
| 4 | "`KDTreeND` matches `KDTree2D`/`KDTree3D` in 2D/3D and brute force in higher dimensions." | Task 4.2 |
| 5 | "Tests listed above pass; ≥ 80 % coverage; `mvn clean install` passes all quality gates; docs updated and the site builds cleanly." | Tasks 1.3, 2.2, 3.2, 4.2, Task 5, Task 6 |

## Current code state

- `src/main/java/com/irurueta/geometry/Point.java`: interface `Point<P extends Point<P>> extends Serializable` with
  `getDimensions()`, `getInhomogeneousCoordinate(int)`, `setInhomogeneousCoordinate(int, double)`, `distanceTo(P)`,
  `sqrDistanceTo(P)`. Implemented only by the abstract `Point2D`/`Point3D` (homogeneous + inhomogeneous subclasses).
  - `Point2D`/`Point3D` throw `IllegalArgumentException` for an invalid coordinate index, define
    `DEFAULT_COMPARISON_THRESHOLD = 1e-10`, `equals(P, threshold)`, `equals(Object)`, abstract `hashCode`, `asArray`,
    `setCoordinates(double[])`, `dotProduct`, static `create(...)` factories and (3D) `centroid`.
- `Box.java`: abstract, `Serializable`; `protected P lo, hi`; protected `Box()` and `Box(lo, hi)` (through a private
  `internalSetBounds`); plain `get/setLo`, `get/setHi`, `setBounds`; `getSqrDistance(P)` loops over
  `point.getDimensions()` with no dimension check; `getDistance(P)`.
  - `Box2D`/`Box3D`: default unit box centred at the origin, `(lo, hi)` and coordinate/`Rectangle` constructors.
  - `KDTree.BoxNode<P> extends Box<P>`: its `setLo`/`setHi`/`setBounds` throw. `BoxND` must not affect it.
- `KDTree.java` (abstract): `MIN_PTS = 3`, `BIG`, `N_TASKS = 50` (stack depth, depends on log n, not on `d`);
  protected constructor `KDTree(Collection<P>, Class<P>)` (line 91):
  - calls `getDimensions()` (line 102) and `createPoint(±BIG)` (line 142) and `copyPoint` **during construction**,
    before any subclass field is initialised: this is the pitfall.
  - queries: `distance`, `locateBoxIndex(P)` (uses `getDimensions()`), `locateBox(P)`, `nearestIndex(P)`,
    `nearestPoint(P)`, `nNearest(int|P, int[]|P[], double[], int)`, `locateNear(P, double, int[]|P[], int)`.
  - abstract `public int getDimensions()`, `protected P createPoint(double)`, `protected P copyPoint(P)`.
  - `KDTree2D`/`KDTree3D` call `super(pts, Point2D.class)` and return constants.
- Tests: `InhomogeneousPoint2DTest` (serialization via `SerializationHelper.serialize/deserialize`), `Box2DTest`,
  `Box3DTest`, `KDTree2DTest` (19 tests), `KDTree3DTest` in `src/test/java/com/irurueta/geometry/`.
- Docs (`docs/`, Antora 3.2.2, `npm run build`): `boxes-kdtrees.adoc` (Box, KDTree, Example, Key classes, Related
  pages), `points-lines-planes.adoc` ("Points: homogeneous vs. inhomogeneous coordinates", Key classes),
  `whats-new.adoc` ("Unreleased"); `CHANGELOG.md` has an `[Unreleased]` section.
- Conventions (CLAUDE.md): member order by visibility, `final var`, no `volatile`, not-thread-safe Javadoc note,
  test names `method_whenCondition_expectedResult`, package-private tests, Javadoc linking the docs page, quality
  gates at `verify`, never commit `build-info.properties`.

## Implementation steps

### Group 1 — N-D point and KDTree base-class support

Parallelizable: yes — Task 1 creates new point files and Task 2 only edits `KDTree.java` (generic, independent of the
point type); their tests touch different files.

- [x] Task 1. Add `PointND` and `InhomogeneousPointND` _(java)_ — `PointND.java`, `InhomogeneousPointND.java` (new), tests in `InhomogeneousPointNDTest` (57 tests; line/branch coverage PointND 98.8%/86.4%, InhomogeneousPointND 98.3%/97.9%), no new Checkstyle/PMD/CPD/SpotBugs issues (`EqualsHashCode` suppression extended to `PointND.java` in `suppressions.xml`, same false positive as `Point2D`/`Point3D`).
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/PointND.java`:
    `public abstract class PointND implements Point<PointND>` (already `Serializable` through `Point`).
    - Constants: `DEFAULT_COMPARISON_THRESHOLD = 1e-10`, `MIN_THRESHOLD = 0.0`.
    - Static factories: `create(final double... coordinates)` and `create(final int dimensions)` returning an
      `InhomogeneousPointND`.
    - Abstract: `asArray()`, `asArray(double[] result)` (IAE on wrong length), `setCoordinates(double... v)`,
      `setCoordinates(PointND point)` (both IAE on a dimension mismatch), `equals(PointND point, double threshold)`,
      `hashCode()`.
    - Concrete, written only against `getDimensions()`/`getInhomogeneousCoordinate(int)`:
      - `distanceTo(PointND)`, `sqrDistanceTo(PointND)` — IAE on dimension mismatch;
      - `equals(PointND)` (default threshold), `equals(Object)` (`obj instanceof PointND`), `toString()`
        (e.g. `PointND[1.0, 2.0, 3.0]`);
      - `isFinite()` — every coordinate finite;
      - arithmetic helpers: `dotProduct(PointND)`, `add(PointND point, PointND result)`,
        `subtract(PointND point, PointND result)`, `scale(double factor, PointND result)` (all IAE on mismatch; result
        may alias `this`) plus convenience `addAndReturnNew(PointND)`, `subtractAndReturnNew(PointND)`,
        `scaleAndReturnNew(double)`;
      - static `centroid(Collection<? extends PointND> points)` / `centroid(points, result)` (IAE on empty or mixed
        dimensions), mirroring `Point3D.centroid`.
    - Javadoc links `boxes-kdtrees.html` and states the class is not thread-safe.
  - [x] Task 1.2. Create `InhomogeneousPointND.java`: `public class InhomogeneousPointND extends PointND`, backed by
    `private double[] coordinates`.
    - Constructors: `(double... coordinates)` (copied; IAE if null or empty), `(int dimensions)` zero point
      (IAE if `< 1`), `(PointND point)` copy, `(Point<?> point)` copying `getInhomogeneousCoordinate(i)` for
      `i < point.getDimensions()` (converts `Point2D`/`Point3D`).
    - `getDimensions()`, `getInhomogeneousCoordinate(int)`/`setInhomogeneousCoordinate(int, double)` (IAE on
      `dim < 0 || dim >= length`), `getCoordinates()` (copy) and `setCoordinates(double...)`, `asArray`.
    - `equals(PointND, threshold)` (IAE if threshold `< MIN_THRESHOLD`; false on dimension mismatch, never throws),
      `hashCode()` via `Arrays.hashCode(coordinates)`.
  - [x] Task 1.3. Add `src/test/java/com/irurueta/geometry/InhomogeneousPointNDTest.java` (and test the abstract part
    through it): constructors (incl. conversion from `InhomogeneousPoint2D`, `HomogeneousPoint3D`), invalid
    dimensions/coordinates, coordinate get/set + index validation, distances vs. a brute-force formula in 1D/4D/7D,
    mismatch exceptions, `equals` with threshold / `equals` / `hashCode`, `toString`, `isFinite` (NaN, ±Infinity),
    every arithmetic helper incl. aliasing, `centroid`, `create` factories, serialization round trip via
    `SerializationHelper`. Run through the `iru-gate-runner` agent with `iru-java-test` (selector
    `InhomogeneousPointNDTest`).
- [x] Task 2. Make `KDTree` support a dimension supplied at construction _(java)_ — `KDTree.java`, tests added to `KDTree2DTest` (hook no-op, stored dimensions); `KDTree2DTest`/`KDTree3DTest`/Voronoi tests and full suite (4875 tests) pass; KDTree 98.5% line / 96.7% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Edit `src/main/java/com/irurueta/geometry/KDTree.java`:
    - Add `private final int dimensions` (the value used during the build; `0` is never stored).
    - Add the protected constructor below; the existing `KDTree(Collection<P>, Class<P>)` keeps its signature and
      behaviour by delegating to a private constructor that resolves the dimension with `getDimensions()` (Java 21:
      `this(...)` arguments cannot call instance methods, so use a private constructor taking a boolean/sentinel
      flag and resolve `getDimensions()` in its body before building). The tree build must use the resolved
      `dimensions` field instead of calling `getDimensions()`.
      ```java
      /**
       * Constructor for implementations whose number of dimensions is only known from the points.
       * @throws IllegalArgumentException if dimensions < 1 or fewer than MIN_PTS points.
       */
      protected KDTree(final Collection<P> pts, final Class<P> clazz, final int dimensions)
      ```
    - Add `protected int getStoredDimensions()` returning the field (used by `KDTreeND.getDimensions()` and
      `createPoint`, which the base constructor invokes before any subclass field exists).
    - Add `protected void validateQueryPoint(final P pt)` — no-op by default — and call it first in
      `locateBoxIndex(P)`, `nearestIndex(P)`, `nNearest(P, int[], double[], int)`, `nNearest(P, P[], double[], int)`
      and `locateNear(P, double, int[]|P[], int)` (avoid calling it twice when one overload delegates to another).
    - Keep member order by visibility (protected constructor next to the existing one; private constructor in the
      private band).
  - [x] Task 2.2. Run the existing `KDTree2DTest`, `KDTree3DTest` (and the Voronoi tests that use `KDTree2D/3D`)
    through `iru-gate-runner` with `iru-java-test` to prove no regression; add to `KDTree2DTest` a test that the
    hook is a no-op for 2D. The new constructor itself is covered by Task 4.2. — tests added to `KDTree2DTest`; regression run passed (KDTree2DTest, KDTree3DTest, Voronoi tests, full suite).

### Group 2 — BoxND and KDTreeND

Parallelizable: yes — both depend on Group 1 but not on each other (`KDTreeND` uses `KDTree.BoxNode`, not `BoxND`); they
create different source and test files.

- [x] Task 3. Add `BoxND` _(java)_ — `BoxND.java`, tests in `BoxNDTest` (42 tests; 100% line / 100% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create `src/main/java/com/irurueta/geometry/BoxND.java`: `public class BoxND extends Box<PointND>`.
    - Constructors: `(int dimensions)` unit box centred at the origin (`lo = -0.5`, `hi = 0.5` per axis; IAE if `< 1`),
      `(PointND lo, PointND hi)` and `(double[] lo, double[] hi)` (IAE on null or different dimensions).
    - `getDimensions()`.
    - Override `setLo`, `setHi`, `setBounds` to reject a point whose dimension differs from the other bound (IAE),
      and `getSqrDistance(PointND)` to reject a query of another dimension (IAE) before delegating to `super`;
      `getDistance` inherits the check.
    - `contains(PointND point)` (inclusive bounds, IAE on mismatch) and `getVolume()` = `Π max(0, hi_i - lo_i)`.
    - `setBounds(double[] lo, double[] hi)` convenience, mirroring `Box2D.setBounds(double...)`.
  - [x] Task 3.2. Add `BoxNDTest.java`: constructors and dimension validation; setter checks;
    `getSqrDistance`/`getDistance` for points inside, outside along one axis and outside along several axes in 1D,
    4D and 7D (against a brute-force formula); `contains` on interior/boundary/exterior points; `getVolume`
    (incl. a degenerate box); serialization round trip. Run through `iru-gate-runner` with `iru-java-test`.
- [x] Task 4. Add `KDTreeND` _(java)_ — `KDTreeND.java`, tests in `KDTreeNDTest` (40 tests; KDTreeND 100% line/branch, KDTree 99.6%, PointND 98.8%, InhomogeneousPointND 98.3% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues. Note: pre-existing `KDTree.locateNear` misses duplicates on a splitting plane when `radius == 0` (affects 2D/3D too); the duplicates test uses radius 1e-6 — worth its own ticket.
  - [x] Task 4.1. Create `src/main/java/com/irurueta/geometry/KDTreeND.java`:
    `public class KDTreeND extends KDTree<PointND>`.
    ```java
    public KDTreeND(final Collection<PointND> pts) {
        super(pts, PointND.class, dimensionsOf(pts));
    }
    ```
    - `private static int dimensionsOf(Collection<PointND>)`: IAE on null/empty collection, null points or mixed
      dimensions (the base constructor rejects fewer than `MIN_PTS` points).
    - `getDimensions()` returns `getStoredDimensions()`; `createPoint(double value)` builds an
      `InhomogeneousPointND` of that dimension filled with `value`; `copyPoint` returns `new InhomogeneousPointND(p)`.
    - Override `validateQueryPoint(PointND)` to throw IAE when the dimension differs.
    - Javadoc: curse of dimensionality (queries approach brute force when `n` is not ≫ `2^d`), not-thread-safe note,
      link to `boxes-kdtrees.html`.
  - [x] Task 4.2. Add `KDTreeNDTest.java`:
    - 2D/3D agreement: for the same random points, `KDTreeND` and `KDTree2D`/`KDTree3D` give the same
      `nearestIndex`, the same `nNearest` index sets and the same `locateNear` sets;
    - 4D–8D random points: `nearestIndex`/`nearestPoint`, `nNearest` (by index and by point) and `locateNear` match
      brute force; `locateBox` contains the query;
    - 1D tree works; duplicates; mixed dimensions, empty collection, fewer than `MIN_PTS` points and query points of
      the wrong dimension rejected with IAE; `getDimensions()`.
    - Run through `iru-gate-runner` with `iru-java-test`, then `iru-java-coverage` for `PointND`,
      `InhomogeneousPointND`, `BoxND`, `KDTreeND`, `KDTree` (≥ 80 %).

### Group 3 — Documentation

Parallelizable: yes — single task.

- [x] Task 5. Update the Antora docs and changelog — `boxes-kdtrees.adoc`, `points-lines-planes.adoc`,
  `whats-new.adoc`, `CHANGELOG.md`; 5D example compiled and run against `target/classes`; `npm run build` clean (no
  warnings, xref `boxes-kdtrees.adoc#any-dimensions` resolves).
  - [x] Task 5.1. `docs/modules/ROOT/pages/boxes-kdtrees.adoc`: new section "Any number of dimensions" introducing
    `PointND`/`InhomogeneousPointND`, `BoxND` (incl. `contains`/`getVolume`) and `KDTreeND`, how the dimension is
    passed to the `KDTree` base class, a short 5D nearest-neighbour example, and the curse-of-dimensionality note;
    add the new classes to "Key classes".
  - [x] Task 5.2. `points-lines-planes.adoc`: mention `PointND` (inhomogeneous only) and its relation to
    `Point2D`/`Point3D` under the points section; add it to "Key classes".
  - [x] Task 5.3. `whats-new.adoc` "Unreleased": ✨ entry; `CHANGELOG.md` `[Unreleased]` → `Added` entry.
  - [x] Task 5.4. Build the site (`npm run build` in `docs/`) and check xrefs/warnings (or run `/iru-update-docs`,
    which `iru-code` invokes anyway, to verify).

### Group 4 — Final verification

Parallelizable: yes — single task.

- [x] Task 6. Full build and quality gates _(java)_ — Javadoc complete, `mvn clean install` green (4957 tests, 0 Checkstyle/PMD/CPD/SpotBugs issues), PointND 98.8 %/86.4 %, InhomogeneousPointND 98.3 %/97.9 %, BoxND 100 %/100 %, KDTreeND 100 %/100 %, KDTree 99.6 %/98.7 % line/branch coverage; license headers present; no source changes needed; build-info.properties reverted.
  - [x] Task 6.1. Run `iru-java-javadoc` on the new/changed classes to confirm complete Javadoc.
  - [x] Task 6.2. Run `mvn clean install` through `iru-gate-runner` (tests, Checkstyle main+test, PMD, CPD,
    SpotBugs) and fix any violation; confirm ≥ 80 % coverage for the new classes.
  - [x] Task 6.3. Revert `src/main/resources/com/irurueta/geometry/build-info.properties`
    (`git checkout -- …`) so it is never committed.
