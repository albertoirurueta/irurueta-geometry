# Implementation Plan

## Task summary

Add Delaunay-based triangulators to the library and the matching values to `TriangulatorMethod`. The ticket (GitHub
issue #43, previously a TODO comment in `TriangulatorMethod.java`, replaced in PR #38 by "A Delaunay triangulator is
not supported yet (GitHub issue #43)") asks for a Delaunay triangulation implementation and a `DELAUNAY_TRIANGULATOR`
value. It points at the Numerical Recipes 3rd ed. `delaunay.h` (`/Users/airurueta/MERIT/books/NR_C302/code/delaunay.h`,
book PDF under `/Users/airurueta/MERIT/books/`) as the algorithm source.

Source: GitHub issue #43
Base branch: develop

Choices made with the user (after explaining the options and researching them online):
- **Two new methods**, both implemented in 2D and 3D:
  - `DELAUNAY_TRIANGULATOR`: pure Delaunay triangulation of a point set (NR algorithm: super-triangle, random-order
    insertion, triangle tree with daughters, edge flips with an in-circle test, fuzzing for degenerate points). The
    result is the triangulation of the convex hull of the points.
  - `CONSTRAINED_DELAUNAY_TRIANGULATOR`: boundary-preserving, near-Delaunay triangulation of any simple polygon
    (concave included). Implemented as ear clipping (`VanGoghTriangulator2D`) followed by an iterative Lawson edge-flip
    pass over interior diagonals only (never over polygon boundary edges), flipping a diagonal when the opposite vertex
    lies strictly inside the circumcircle and the quadrilateral is strictly convex. Not a full CDT (no Steiner points),
    so it is Delaunay only where the polygon boundary allows it. Reference: Mei, Tipper, Xu, "Ear-clipping Based
    Algorithms of Generating High-quality Polygon Triangulation" (arXiv:1212.6038).
- **Polygon input rule** ("triangulating a polygon without extra information preserves its boundaries"):
  `DelaunayTriangulator2D.triangulate(Polygon2D)` first checks polygon convexity; a convex polygon is triangulated
  with the pure Delaunay algorithm (identical boundary, since the hull is the polygon), a non-convex polygon is
  delegated to the constrained algorithm so its boundary is preserved. The `List<Point2D>` overloads of
  `DelaunayTriangulator2D` always treat the list as an unordered point set (pure Delaunay, convex hull result), as the
  ticket's algorithm defines. `ConstrainedDelaunayTriangulator2D` always treats vertices as an ordered polygon
  boundary (like Van Gogh).
- **3D**: Newell-normal projection. The 3D vertices (planar or not) are projected onto the plane orthogonal to their
  Newell normal, the 2D triangulator runs, and triangles are mapped back to the original 3D vertices (so every output
  triangle uses original vertices). Documented limit: strongly non-planar polygons may yield overlapping or
  inverted projections. True 3D tetrahedralization is out of scope: it yields tetrahedra (4-vertex volume cells), which
  do not fit `Triangulator3D`'s `List<Triangle3D>` surface contract.
- `DEFAULT_TRIANGULATOR_METHOD` values stay `VAN_GOGH_TRIANGULATOR` (public behavior preserved). New enum values are
  appended after `VAN_GOGH_TRIANGULATOR` so existing ordinals do not change.
- Per `CLAUDE.md`: no `volatile`/synchronization (document non-thread-safety), no Hungarian notation, public API only
  extended, no dropped TODOs (the issue #43 comment in `TriangulatorMethod` is removed because it is implemented here).
- **Dependency reuse check** (`irurueta-algebra` 1.4.1, `irurueta-numerical` 1.7.1): no Delaunay/triangulation,
  orientation/in-circle predicate or convexity routines exist there, so they are written in this library: the triangle
  tree/flip algorithm is a direct port of NR, the in-circle test is the 4x4-determinant form (translated to the query
  point to reduce cancellation), not the NR circumcircle-radius form (`Triangle2D.circumscribedCircle` throws on
  colinear input and is slower in the inner loop; justify in Javadoc). The pseudo-random insertion order uses a
  fixed-seed `java.util.SplittableRandom` (deterministic results, no dependency needed).
  **To report to the user at the end:** robust (adaptive-precision) orientation and in-circle predicates, and
  a Delaunay/triangulation module, would be good candidates for `irurueta-numerical` or `irurueta-algebra`.
- References to cite in Javadoc and `reference.adoc` (only sources actually consulted): Numerical Recipes 3rd ed.
  (Press et al., 2007) Delaunay triangulation section / `delaunay.h`; Mei, Tipper, Xu (arXiv:1212.6038); the Newell
  method for polygon normals as described in the OpenFlipper `Triangulator` source
  (graphics.rwth-aachen.de OpenFlipper documentation). Do not cite anything not read.

Open clarifications: none

## Acceptance criteria coverage

The ticket states no explicit acceptance criteria; they are derived from its request.

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | derived: `TriangulatorMethod` has a `DELAUNAY_TRIANGULATOR` value (and `CONSTRAINED_DELAUNAY_TRIANGULATOR`) and the "not supported yet (#43)" comment is gone | Task 1, Task 7 |
| 2 | derived: a Delaunay triangulation implementation exists (`DelaunayTriangulator2D`) based on the Numerical Recipes algorithm, producing triangles satisfying the empty-circumcircle property, covering the convex hull | Task 2 |
| 3 | derived: triangulating a polygon preserves its boundary (convex: pure Delaunay; concave: constrained method), with near-Delaunay quality | Task 2, Task 3 |
| 4 | derived: any 3D polygon, including non-planar, can be converted into `Triangle3D`s via the Delaunay methods | Task 4, Task 5, Task 6 |
| 5 | derived: `Triangulator2D.create(method)`, `Triangulator3D.create(method)` and `Polygon2D`/`Polygon3D.setTriangulatorMethod` work with the new values, with the existing Van Gogh behavior unchanged | Task 7 |
| 6 | derived: documented (Antora docs, What's New, CHANGELOG), tested (>= 80% coverage) and passing Checkstyle/PMD/CPD/SpotBugs | Task 2 to Task 8 |

## Current code state

- Project type `java-library`: Java 21, Maven (no wrapper), single module `com.irurueta.geometry`; quality gates at
  `mvn verify` (Checkstyle, PMD, CPD, SpotBugs), `-Dquality.skip=true` to skip. Language key for all code tasks: `java`.
- `src/main/java/com/irurueta/geometry/TriangulatorMethod.java`: enum with `VAN_GOGH_TRIANGULATOR` and the trailing
  comment `// A Delaunay triangulator is not supported yet (GitHub issue #43).`
- `Triangulator2D` / `Triangulator3D` (abstract): `MIN_VERTICES = 3`, `DEFAULT_TRIANGULATOR_METHOD`, `getMethod()`,
  `triangulate(Polygon)`, `triangulate(List<Point>)`, `triangulate(List<Point>, List<int[]>)` (indices of the original
  vertices per triangle, may be null), static `create()` / `create(TriangulatorMethod)`, the latter a `switch` with a
  single `default -> new VanGoghTriangulator2D/3D()` branch (needs explicit cases).
- `VanGoghTriangulator2D` / `VanGoghTriangulator3D`: ear clipping; throw `TriangulatorException` for < 3 vertices or
  degenerate/unclipable polygons; its `triangulate(vertices, indices)` supplies the index triplets the constrained
  method reuses.
- `Triangle2D` (`signedArea`, `isInside`, `areVerticesColinear`, `circumscribedCircle`), `Triangle3D`, `Polygon2D`,
  `Polygon3D` (hold a `TriangulatorMethod`, call `Triangulator{2,3}D.create(triangulatorMethod)` in `triangulate()`),
  `TriangulatorException extends GeometryException`.
- Tests: `Triangulator2DTest`, `Triangulator3DTest`, `VanGoghTriangulator2DTest`, `VanGoghTriangulator3DTest`,
  `Polygon2DTest`, `Polygon3DTest` under `src/test/java/com/irurueta/geometry/`.
- Docs: `docs/modules/ROOT/pages/triangles-polygons.adoc` (section "Triangulation: ear clipping", currently says a
  Delaunay triangulator "is listed as a TODO but not implemented"), `reference.adoc`, `whats-new.adoc` (`== Unreleased`),
  root `CHANGELOG.md` (`## [Unreleased]`).
- Reference algorithm: `delaunay.h` (282 lines): `Triel` (3 vertex ids `p`, 3 daughter ids `d`, `stat`), `Delaunay`
  (points + 3 super-triangle vertices, random permutation, `insertapoint`, `whichcontainspt`, `storetriangle`,
  `erasetriangle`, line/triangle hash tables, `fuzz`/`bigscale` constants, degenerate-point fuzzing).
- New files (planned): `DelaunayTriangulator2D`, `ConstrainedDelaunayTriangulator2D`, package-private
  `PlanarProjection` (Newell normal + 2D basis helper), `DelaunayTriangulator3D`, `ConstrainedDelaunayTriangulator3D`
  and their tests.

## Implementation steps

### Group 1 (Parallelizable: no — Task 2 returns `TriangulatorMethod.DELAUNAY_TRIANGULATOR` added by Task 1)

- [x] Task 1. Add the new `TriangulatorMethod` values _(java)_ — TriangulatorMethodTest added (100% line coverage), no new quality issues.
  - [x] Task 1.1. In `TriangulatorMethod.java` append `DELAUNAY_TRIANGULATOR` and `CONSTRAINED_DELAUNAY_TRIANGULATOR`
    after `VAN_GOGH_TRIANGULATOR` with Javadoc (pure point-set Delaunay / boundary-preserving near-Delaunay) and
    remove the "not supported yet (GitHub issue #43)" comment.
  - [x] Task 1.2. Add a small `TriangulatorMethodTest` (values order/ordinal of `VAN_GOGH_TRIANGULATOR` unchanged,
    `valueOf` of the new names).
- [x] Task 2. Implement `DelaunayTriangulator2D` (pure Delaunay, NR port) _(java)_ — DelaunayEngine (package-private port, 97% line) + DelaunayTriangulator2D (99% line), 15 tests in DelaunayTriangulator2DTest, Checkstyle/PMD/CPD/SpotBugs clean. Non-convex polygons use a temporary Van Gogh path (comment pointing to Task 3.3, which Group 2 must replace).
  - [x] Task 2.1. Create `DelaunayTriangulator2D extends Triangulator2D`: `getMethod()` returns
    `DELAUNAY_TRIANGULATOR`; Javadoc states non-thread-safety, references (NR, boundary/convex-hull semantics).
  - [x] Task 2.2. Port `delaunay.h` to Java with internal package-private classes/arrays (no public API): triangle store
    with vertex ids, daughter ids and status, `whichContainsPoint` (strict), `insertPoint` with flip task stack and
    the in-circle determinant predicate, super-triangle of `bigscale`, fixed-seed `SplittableRandom` permutation,
    fuzz retries (3 attempts) then `TriangulatorException` ("points degenerate even after fuzzing"). Use a growable
    structure instead of the NR fixed `10*npts+1000` tree array and a `HashMap<Long, Integer>` in place of
    `Hash<Ullong,...>`; drop triangles touching the super-triangle vertices.
  - [x] Task 2.3. Implement `triangulate(List<Point2D>)` and `triangulate(List<Point2D>, List<int[]>)` (point set;
    `< MIN_VERTICES`, all colinear/coincident points or non-finite/at-infinity points throw `TriangulatorException`;
    when `indices` is not null it is cleared/filled with the original vertex indices of each triangle, counter-
    clockwise; input points never modified, output triangles use the original `Point2D` instances).
  - [x] Task 2.4. Implement `triangulate(Polygon2D)`: if the polygon is convex (package-private static
    `isConvex(List<Point2D>)` helper with a relative tolerance) use the pure algorithm on its vertices; otherwise
    delegate to `ConstrainedDelaunayTriangulator2D` (compile-dependent on Task 3's class; add the delegation call
    when Task 3 lands, see Task 3.3).
  - [x] Task 2.5. Add `DelaunayTriangulator2DTest`: 3 points, square, regular polygon, random point clouds (assert
    every triangle's circumcircle contains no other input point within tolerance, union area equals convex-hull
    area, triangle count `2n - 2 - h`), duplicate and colinear points, < 3 points, huge/tiny scale, indices overload,
    `getMethod()`, convex polygon, determinism between calls.
  - [x] Task 2.6. Delegate to `iru-gate-runner` (`iru-java-test` with selector `DelaunayTriangulator2DTest,
    TriangulatorMethodTest`) to run the tests of this group.

### Group 2 (Parallelizable: yes)

- [x] Task 3. Implement `ConstrainedDelaunayTriangulator2D` _(java)_ — ConstrainedDelaunayTriangulator2DTest (9 tests) added, DelaunayTriangulator2DTest.testConcavePolygon tightened; delegation wired; clockwise polygons reversed before ear clipping; 97% line / 93% branch coverage, Checkstyle/PMD/CPD/SpotBugs clean (mvn verify).
  - [x] Task 3.1. Create `ConstrainedDelaunayTriangulator2D extends Triangulator2D` with `getMethod()` returning
    `CONSTRAINED_DELAUNAY_TRIANGULATOR`; ordered-polygon semantics for all overloads; `< MIN_VERTICES` throws
    `TriangulatorException`.
  - [x] Task 3.2. Algorithm: obtain triangles and original-vertex indices from `VanGoghTriangulator2D`, build the edge ->
    triangle adjacency, mark polygon boundary edges (consecutive vertex indices) as locked, then run a Lawson loop
    over unlocked edges: flip when the opposite vertex is strictly inside the circumcircle (reuse the in-circle
    predicate of Task 2 as a package-private static) and the quadrilateral is strictly convex; bound the number of
    sweeps to avoid cycling on co-circular points (strict inequality plus a sweep cap, then stop).
  - [x] Task 3.3. Wire the delegation of Task 2.4 (`DelaunayTriangulator2D.triangulate(Polygon2D)` -> constrained for
    non-convex polygons).
  - [x] Task 3.4. Add `ConstrainedDelaunayTriangulator2DTest`: concave L/U/star polygons (boundary edges all present as
    triangle edges, total area equals polygon area, no overlaps), convex polygon (Delaunay property holds), quality
    check (minimum angle not worse than the plain ear-clipping result), degenerate input, indices overload.
  - [x] Task 3.5. Delegate test run to `iru-gate-runner` (selector `ConstrainedDelaunayTriangulator2DTest,
    DelaunayTriangulator2DTest`).
- [x] Task 4. Add 2D-to-3D projection helper _(java)_ — PlanarProjection (constructor computes Newell normal/basis, getters for tests) + PlanarProjectionTest (7 tests), 100% line / 91% branch coverage, quality gates clean.
  - [x] Task 4.1. Create package-private `PlanarProjection`: compute the Newell normal of an ordered 3D vertex list,
    throw `TriangulatorException` if its length is (relatively) ~0 (colinear/degenerate), build an orthonormal basis
    `(u, v)` of the plane, expose `project(List<Point3D>) -> List<Point2D>` (inhomogeneous coordinates, not
    modifying input). Document that non-planar polygons are projected along the Newell normal. Reuse `Matrix`/
    `Utils` from `irurueta-algebra` only if it simplifies the basis construction; a plain cross-product is
    acceptable (justify in a comment).
  - [x] Task 4.2. Add `PlanarProjectionTest` (XY/XZ/YZ planes, tilted plane, non-planar quad, degenerate polygon,
    orientation preserved).

### Group 3 (Parallelizable: yes — both only depend on Tasks 2-4 already landed)

- [x] Task 5. Implement `DelaunayTriangulator3D` _(java)_ — DelaunayTriangulator3D + shared package-private ProjectedTriangulation helper (avoids CPD duplication), DelaunayTriangulator3DTest (6 tests), 100% line/branch coverage, mvn verify clean.
  - [x] Task 5.1. Create `DelaunayTriangulator3D extends Triangulator3D` (`getMethod()` -> `DELAUNAY_TRIANGULATOR`):
    project with `PlanarProjection`, call `DelaunayTriangulator2D.triangulate(points, indices)`, rebuild `Triangle3D`s
    from the original vertices using the returned indices. Same overload semantics as the 2D class
    (`Polygon3D` overload follows the convex/non-convex rule via the projected polygon).
  - [x] Task 5.2. Add `DelaunayTriangulator3DTest` (planar cloud in tilted plane equals the 2D result, mild non-planar
    polygon, concave 3D polygon preserved through the constrained delegation, invalid input, indices overload,
    `getMethod()`).
- [x] Task 6. Implement `ConstrainedDelaunayTriangulator3D` _(java)_ — ConstrainedDelaunayTriangulator3DTest (4 tests), 100% line/branch coverage, mvn verify clean (Checkstyle/PMD/CPD/SpotBugs).
  - [x] Task 6.1. Create `ConstrainedDelaunayTriangulator3D extends Triangulator3D` (`getMethod()` ->
    `CONSTRAINED_DELAUNAY_TRIANGULATOR`) following the same projection pipeline with
    `ConstrainedDelaunayTriangulator2D`.
  - [x] Task 6.2. Add `ConstrainedDelaunayTriangulator3DTest` (concave planar polygon in a tilted plane, non-planar
    polygon, boundary edges preserved, indices overload).
  - [x] Task 6.3. Delegate test run of Group 3 to `iru-gate-runner` (selector `*DelaunayTriangulator3DTest,
    PlanarProjectionTest`).

### Group 4 (Parallelizable: no — Task 7 needs all triangulator classes; Task 8 documents the final API)

- [x] Task 7. Wire the factories and polygons _(java)_ — explicit factory cases; Triangulator2D/3DTest and Polygon2D/3DTest extended; full suite 4122 tests green (an unrelated random MSACLine2DRobustEstimatorTest flake in the first run, passes alone and on rerun); coverage: DelaunayEngine 97%, DelaunayTriangulator2D 99%, ConstrainedDelaunayTriangulator2D 97%, PlanarProjection 100%, ProjectedTriangulation/3D classes 100%; mvn clean install clean (Checkstyle/PMD/CPD/SpotBugs), javadoc clean.
  - [x] Task 7.1. `Triangulator2D.create(TriangulatorMethod)` and `Triangulator3D.create(TriangulatorMethod)`: replace the
    single-`default` switch with explicit cases for `VAN_GOGH_TRIANGULATOR`, `DELAUNAY_TRIANGULATOR` and
    `CONSTRAINED_DELAUNAY_TRIANGULATOR` (keep `default` for Van Gogh so unknown future values stay safe); update
    Javadoc of the factory methods.
  - [x] Task 7.2. Extend `Triangulator2DTest` / `Triangulator3DTest` (factory returns the right class and `getMethod()`
    for every enum value, `create()` still Van Gogh) and `Polygon2DTest` / `Polygon3DTest` (`setTriangulatorMethod`
    with each new value, `getTriangles()` / `isInside` results consistent with Van Gogh for the same polygon).
  - [x] Task 7.3. Run the full unit suite via `iru-gate-runner` (`iru-java-test`) and coverage of the new classes via
    `iru-java-coverage` (target >= 80%); fix gaps.
  - [x] Task 7.4. Run the quality gates (`iru-java-code-quality`: Checkstyle, PMD, CPD, SpotBugs, or
    `mvn clean install`) and the Javadoc audit (`iru-java-javadoc`) for the new classes; fix violations; never commit
    the regenerated `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`).
- [x] Task 8. Update documentation (untagged) — triangles-polygons.adoc, reference.adoc, whats-new.adoc, CHANGELOG.md updated.
  - [x] Task 8.1. Run `/iru-update-docs`: in `docs/modules/ROOT/pages/triangles-polygons.adoc` rewrite the
    triangulation section (new methods, when to use each, boundary/convex-hull semantics, 3D Newell projection and its
    non-planarity limit, remove the "TODO" sentence, add a short usage example); add the consulted references to
    `reference.adoc` (`bib-...` anchors).
  - [x] Task 8.2. Add a bullet to `== Unreleased` in `docs/modules/ROOT/pages/whats-new.adoc` and an `### Added` entry
    to `CHANGELOG.md` (#43).
  - [x] Task 8.3. Final: report to the user which features belong in the dependency libraries (robust orientation /
    in-circle predicates and a Delaunay/triangulation module in `irurueta-numerical` or `irurueta-algebra`).
