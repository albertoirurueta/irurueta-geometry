# Implementation Plan

## Task summary

`DelaunayTriangulator2D` can return fewer triangles than needed, or an empty list without an exception, when the points
are very thin. `AutomaticTriangulator2D` has the same problem for convex polygons of 5 or more vertices, because its
fallback to ear clipping only runs after a `TriangulatorException`. After this change the triangles always cover the
convex hull of the distinct points, or a `TriangulatorException` is thrown.

Source: GitHub issue #126
Base branch: develop
Evidence: none

Choices made on the user's behalf (challenge them in review):
- **Repair, not only detect**: the first criterion asks for 3 triangles with both classes, so `DelaunayTriangulator2D`
  itself must triangulate the example. When the result of the engine does not cover the hull, a second algorithm is used:
  the points are swept in lexicographic order, each new point is joined to the hull edges that it sees, and the result is
  made Delaunay with the existing `ConstrainedDelaunayTriangulator2D.flip`. It needs no super-triangle, so it has no hull
  triangles to lose.
- *Results that are complete today do not change*: the engine and `fillHullPockets` still run first, and their result is
  returned if it covers the hull.
- *Alternatives rejected*: using `DelaunayTriangulatorND` as the second algorithm (it never lost area in clouds of
  1 x 0.01 and 1 x 0.001, but threw for a few of the second ones and for most small clouds of 1 x 1e-5), and changing the
  super-triangle (a finite one can always lose hull triangles, and valid results would change).
- *Two tolerances of the covered area*, relative to the area of the hull: `1e-9` to accept the result of the engine, and
  `1e-6` to accept the one of the sweep. The sweep only misses the triangles discarded as degenerate, which add up in
  dense inputs (about 4e-9 for a circle of 100000 points), so a single strict value would make valid inputs throw.
- *No public API changes*. `AutomaticTriangulator2D`, the 3D classes, `AlphaShapeTriangulator2D` and `VoronoiDiagram2D`
  need no code changes: all of them use `DelaunayTriangulator2D`.
- *irurueta dependencies*: none has a 2D triangulation or convex hull. `RobustPredicates.orientSign` of irurueta-algebra
  is reused for the exact orientation.

The approach was prototyped outside the repository: no wrong areas nor exceptions in 6000 random thin clouds (1 x 0.01,
1 x 0.001 and 1 x 1e-5) in 2D and in 3D (before: 3576 wrong in 2D and 1947 in 3D), and the 576 related tests pass. It also
fixes two cases not reported in the issue: `VoronoiDiagram2D` threw `VoronoiException` for many thin clouds, and a circle
of 20000 points gave 18612 triangles instead of 19998.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The example gives 3 triangles with a total area of 0.05 with both classes." | unit tests `DelaunayTriangulator2DTest`, `AutomaticTriangulator2DTest` | Task 1, Task 2.1, Task 3.1 | text |
| 2 | "A test with random thin clouds (1 x 0.01 and 1 x 0.001) checks that the area of the triangles is the area of the hull, or that an exception is thrown." | unit test `DelaunayTriangulator2DTest` | Task 1, Task 2.2 | text |
| 3 | "The 3D versions, which project on a plane, are checked too." | unit tests `DelaunayTriangulator3DTest`, `AutomaticTriangulator3DTest` | Task 4 | text |
| 4 | "The "very thin clouds" notes of the triangulation pages are updated." | `/iru-update-docs`, manual: read the pages | Task 6 | none |
| 5 | derived: never an incomplete result without an exception | unit test `DelaunayTriangulator2DTest` | Task 1.3, Task 2.4 | text |

## Current code state

All classes are in `src/main/java/com/irurueta/geometry/` (Java 21, Maven, single module `java-library`).

- `DelaunayTriangulator2D.triangulateForVoronoi(vertices)` is the only code path, shared by `triangulate(vertices,
  indices)`, `triangulatePolygon` (convex polygons), `AlphaShapeTriangulator2D` and `VoronoiDiagram2D`. It merges duplicated
  points, runs `DelaunayEngine`, drops the triangles that use the super-triangle or have an area not above `minArea`, calls
  `fillHullPockets` and then `ConstrainedDelaunayTriangulator2D.flip`. The result is never checked.
- `DelaunayEngine` scales its super-triangle with the width and height of the bounding box separately, so for thin inputs it
  is thin too and many circumcircles contain its vertices.
- `fillHullPockets` returns without doing anything if there are no triangles or the boundary is not a single simple loop.
- `AutomaticTriangulator2D.triangulate` and `AutomaticTriangulator3D.triangulate` fall back to ear clipping only in a
  `catch (TriangulatorException)`. `ProjectedTriangulation` projects 3D points and uses `DelaunayTriangulator2D`.
- `area(x, y, i, j, k)` returns **twice** the signed area, and `minArea(x, y)` is `1e-12` times the squared size.
- `RobustPredicates.orientSign(double[] points, int d)` is already used by `DelaunayTriangulatorND`.
- Test helpers: `DelaunayTriangulator2DTest` has `hullArea`, `totalArea`, `assertDelaunay` (absolute tolerance, too weak
  for thin clouds) and `vertices(double...)`; `AutomaticTriangulator2DTest` has `points(double...)`;
  `DelaunayTriangulator3DTest` has `onTiltedPlane(x, y)` and `area`; `AutomaticTriangulator3DTest` has `points`.
- Docs in `docs/modules/ROOT/pages/` that describe the defect: `triangulation-delaunay.adoc` (`#triangulator-2d`,
  `#thin-clouds`, `#numerics`), `triangulation.adoc` and `triangulation-automatic.adoc`.

## Implementation steps

### Group 1 (Parallelizable: no — Task 2 tests the code of Task 1, and both belong to the same class)

- [x] Task 1. Always cover the convex hull in `DelaunayTriangulator2D` _(java)_ — DelaunayTriangulator2D (99% line, 92% branch), Javadoc of DelaunayEngine updated; no new Checkstyle/PMD/CPD/SpotBugs issues. Deviation: the engine result is also required to use every distinct point (`usesAllPoints`), because the thin grid returned 663 big overlapping triangles with the right total area. Added later, at the user's request: the boundary must also be a single simple loop (`boundaryLoop`, extracted from `fillHullPockets`), because in thin grids an edge could face several shorter ones.
  - [x] Task 1.1. Add a `private static List<int[]> sweep(List<Integer> points, double[] x, double[] y)`, documented,
    returning counter-clockwise triangles that tile exactly the convex hull of the distinct points:
    - sort the indices by X and then by Y (a comparator is needed because ties in X must be broken by Y, which the sorters
      of irurueta-sorting do not do; say so in a comment)
    - keep the lower and upper chains of the hull in two `int[]` used as stacks. For each point `p`, while the last two
      points `a, b` of the lower chain turn clockwise with `p`, add the triangle `(a, p, b)` and pop `b`; while those of the
      upper chain turn counter-clockwise, add `(a, b, p)` and pop `b`; then push `p` in both chains
    - use the exact sign of `RobustPredicates.orientSign(new double[]{...}, 2)`, with a single reused buffer, so that the
      triangles are consistent with each other however thin the input is
  - [x] Task 1.2. Add `private static double totalArea(List<int[]> tris, double[] x, double[] y)`, the sum of `area(...)`
    (twice the area), and `private static boolean isCovered(List<int[]> tris, double[] x, double[] y, double hullArea,
    double tolerance)`, true if the difference of areas is not larger than `tolerance * hullArea` (false for `NaN`)
  - [x] Task 1.3. At the end of `triangulateForVoronoi`, after the existing flip:
    ```java
    final var swept = sweep(uniqueToOriginal, x, y);
    final var hullArea = totalArea(swept, x, y);
    if (isCovered(tris, x, y, hullArea, ENGINE_COVERAGE_TOLERANCE)) {
        return new Triangulation2D(tris, uniqueToOriginal);
    }
    // flat triangles take part in the flips, otherwise they would block them, and are discarded afterwards
    ConstrainedDelaunayTriangulator2D.flip(swept, Set.of(), x, y, 0.0);
    swept.removeIf(tri -> area(x, y, tri[0], tri[1], tri[2]) <= minArea);
    if (!isCovered(swept, x, y, hullArea, SWEEP_COVERAGE_TOLERANCE)) {
        throw new TriangulatorException("convex hull cannot be covered");
    }
    return new Triangulation2D(swept, uniqueToOriginal);
    ```
    Declare the constants `ENGINE_COVERAGE_TOLERANCE = 1e-9` and `SWEEP_COVERAGE_TOLERANCE = 1e-6` as `private static
    final`, explaining in their Javadoc why there are two. Extract a helper if PMD complains about the length
  - [x] Task 1.4. Update the Javadoc: class, `triangulate(vertices, indices)`, `triangulateForVoronoi` (including their
    `@throws`) and `fillHullPockets` (its incomplete results are now detected by the caller), plus the paragraph about the
    finite super-triangle of `DelaunayEngine`. Cite de Berg et al., *Computational Geometry*, 3rd ed., chapters 1 (hull by
    incremental sweep) and 9 (edge flips), only as background
- [x] Task 2. Test `DelaunayTriangulator2D` with thin inputs, in `DelaunayTriangulator2DTest` _(java)_ — 7 tests added, all pass (full build: 7758 tests, quality gates green).
  - [x] Task 2.1. The pentagon of the issue `(0,0),(1,0),(2,0.01),(3,0.03),(4,0.06)`, through the list and `Polygon2D`
    overloads, with and without indices: 3 counter-clockwise triangles, total area 0.05, indices matching the vertices
  - [x] Task 2.2. Random clouds with a fixed seed, in boxes of 1 x 0.01 and 1 x 0.001, between 4 and 60 points, a few
    hundred iterations per box, also rotated: the total area is `hullArea(points)` with a tolerance **relative** to it
    (1e-6), there are `2n - 2 - hullSize` triangles, all counter-clockwise, and no point is inside a circumcircle with a
    tolerance relative to the size of the four points. These boxes must never throw: an exception fails the test
  - [x] Task 2.3. Other inputs that lost triangles: a thin grid (30 x 30, heights scaled by 0.001, 1682 triangles), points
    on a thin parabola (`y = 0.01 x^2`, 50 points, 48 triangles), a thin cloud with duplicated points (the indices refer to
    the first occurrences) and a circle of 20000 points (19998 triangles)
  - [x] Task 2.4. A cloud so thin that its triangles are degenerate (1 x 1e-10, 30 points, not colinear for
    `areColinear`) throws `TriangulatorException`
  - [x] Task 2.5. Run the test class through the `iru-gate-runner` agent
    (`Skill({skill: "iru-java-test", args: "DelaunayTriangulator2DTest"})`)

### Group 2 (Parallelizable: yes)

- [x] Task 3. Test `AutomaticTriangulator2D` _(java)_ — 2 tests in AutomaticTriangulator2DTest, pass
  - [x] Task 3.1. In `AutomaticTriangulator2DTest`, the pentagon of the issue, in both orientations and with indices: 3
    triangles and total area 0.05
  - [x] Task 3.2. Random thin strictly convex polygons (points on a flattened ellipse at sorted random angles, 5 to 40
    vertices, heights scaled by 0.01 and 0.001): `n - 2` triangles with the area of the polygon
- [x] Task 4. Test the 3D versions _(java)_ — 3 tests added (DelaunayTriangulator3DTest 2, AutomaticTriangulator3DTest 1), pass; expected area on the tilted plane z=0.5x+0.25y+1 is multiplied by sqrt(1.3125)
  - [x] Task 4.1. In `DelaunayTriangulator3DTest`, the pentagon of the issue on the tilted plane through the list and
    `Polygon3D` overloads, and random thin clouds (1 x 0.01 and 1 x 0.001) on that plane: the total area is the one of the
    hull, with a relative tolerance of 1e-6
  - [x] Task 4.2. In `AutomaticTriangulator3DTest`, the pentagon of the issue on the tilted plane: 3 triangles, area 0.05
- [x] Task 5. Test the other users of `DelaunayTriangulator2D` _(java)_ — 1 test in VoronoiDiagram2DTest, 1 in AlphaShapeTriangulator2DTest, pass
  - [x] Task 5.1. In `VoronoiDiagram2DTest`, diagrams of random thin clouds (1 x 0.001) are built without
    `VoronoiException`
  - [x] Task 5.2. In `AlphaShapeTriangulator2DTest`, an infinite alpha gives 3 triangles of total area 0.05 for the pentagon
    of the issue

### Group 3 (Parallelizable: yes)

- [x] Task 6. Update the documentation pages with `/iru-update-docs` (target: antora) — edited directly (skill not invoked); also `voronoi-diagrams.adoc` updated
  - [x] Task 6.1. `triangulation-delaunay.adoc`: the steps and the mermaid diagram of `#triangulator-2d` (coverage check,
    sweep and flips, exception), the "Very thin clouds" note (keep the `#thin-clouds` anchor; it is no longer a defect:
    explain what is done, both tolerances and when it throws), and the finite super-triangle and complexity bullets of
    `#numerics` (the sweep adds stem:[O(N\log N)]; the flips after it are quadratic in the worst case and only run when
    the engine fails)
  - [x] Task 6.2. `triangulation.adoc`: the `DELAUNAY` and `AUTOMATIC` rows of both tables and the paragraph of "Degenerate
    inputs"; `triangulation-automatic.adoc`: the bullet about thin polygons and the row of the table of degenerate inputs
  - [x] Task 6.3. Check whether `voronoi-diagrams.adoc` (`hull-repair`) describes the 2D repair, and update it if so. Search
    the docs for any other mention (`grep -rn "thin-clouds"`)
- [x] Task 7. Add the change to `CHANGELOG.md` (`[Unreleased]`, `### Fixed`) and to `whats-new.adoc` (`Unreleased`)
  - [x] Task 7.1. Mention #126, the thin polygons and clouds in 2D and 3D, the exception instead of an incomplete result, and
    that thin `VoronoiDiagram2D`s and dense circles are fixed too

Verification: after each group, run the affected tests through the `iru-gate-runner` agent. At the end run
`mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc) and `mvn javadoc:javadoc -Dshow=private`, and restore
`src/main/resources/com/irurueta/geometry/build-info.properties`.
