# Implementation Plan

## Task summary

The ear clipping triangulators (`VanGoghTriangulator2D`/`3D`) have two defects (found by irurueta-geometry-io#37):

1. For 3 colinear vertices they return an empty list instead of throwing `TriangulatorException`.
2. Their ear test uses absolute tolerances, so the result depends on the units of the polygon. Tiny valid polygons are
   rejected, also by every method that delegates to ear clipping.

Goal: a degenerate polygon always throws, and a polygon and any scaled copy of it give the same triangulation.

Source: GitHub issue #111
Base branch: develop
Evidence: none

Exploration (scratchpad prototype, 3,000 random polygons at scales 1, 1e-6 and 1e6) found more causes than the issue
lists. All are needed to meet the second acceptance criterion, so all are in scope:

- The fixed `1e-9` thresholds are also *below* rounding error for large polygons: at `1e6` some polygons throw or produce
  triangles outside the polygon.
- `Polygon3D.getAngleBetweenOrientations` calls `Math.acos` on an unclamped dot product. Rounding can give
  `-1.0000000000000002`, hence `NaN`, which `isOrientationReversed` reads as "not reversed", so a reflex corner is accepted
  as an ear. `VanGoghTriangulator3D` returned invalid triangles for about 24 % of random concave polygons on arbitrary
  planes, even with the relative tolerance in place.
- Polygon vertices are matched against triangle vertices with `equals` (absolute `1e-10`), which breaks at scale `1e-11`.
- The 2D orientation test compares with exactly `0`, so colinear corners are treated differently depending on rounding.

Choice made with the user:
- **Co-circular ties.** When 4 or more vertices lie on one circle several triangulations are equally valid and rounding
  selects one. The edge flip test of `ConstrainedDelaunayTriangulator2D` gets a relative tolerance so that ties are not
  flipped. The pure Delaunay engine is **not** changed: `DELAUNAY_TRIANGULATOR` and `AUTOMATIC_TRIANGULATOR` (and the 2D
  methods that fall back to them) may still pick a different, equally valid split at another scale. This is documented.

Choices made on the user's behalf (challenge them in review):
- **Tolerance**: `1e-12 * L^2` for areas and `1e-12 * L` for coordinates, with `L` the longest side of the axis-aligned
  bounding box of the *original* polygon. This reuses `DelaunayTriangulator2D.RELATIVE_TOLERANCE` and `minArea`, already
  used by the Delaunay methods and `PlanarProjection`, instead of adding a second rule. The issue suggests the diagonal or
  the perimeter only as examples.
- **Tie tolerance** is relative to the four points of the flip, not to the polygon. With the polygon size, dense inputs
  (edges around `1e-3` of the polygon size) would stop flipping real violations.
- A triangulation whose triangles are **all** degenerate throws. A colinear *final* triangle is still dropped when other
  valid triangles exist (current behaviour, e.g. a square with an extra vertex in the middle of a side).
- Default thresholds of `Triangle2D`/`3D`, `Polygon2D`/`3D` and `Point2D`/`3D` do not change: they are public API.
- No public signature changes. `VanGoghTriangulator3D.isEar(Triangle3D, List<Point3D>)` keeps its signature and now uses a
  tolerance relative to the polygon passed.

Behaviour change to mention in the release notes: `Polygon2D`/`Polygon3D` methods that triangulate lazily (`isInside`,
`getTriangles`...) now throw `TriangulatorException`, which they already declare, for a polygon with 3 colinear vertices.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`VanGoghTriangulator2D`/`3D` throw `TriangulatorException` for 3 colinear vertices, through every overload." | unit tests `VanGoghTriangulator2DTest`, `VanGoghTriangulator3DTest` | Task 3, Task 4 | text |
| 2 | "Every `TriangulatorMethod` triangulates a valid polygon and the same polygon scaled by `1e-6` and `1e6` into the same index triangles (tested for convex and concave polygons)." | parameterized unit tests `Triangulator2DTest`, `Triangulator3DTest` | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6 | text |
| 3 | "The tolerance used by the ear test is documented in the Javadoc and in the \"Triangles and Polygons\" page." | Javadoc build in `mvn clean install`; `/iru-update-docs` and Antora build | Task 3, Task 4, Task 7 | text |
| 4 | "Released as a snapshot. irurueta-geometry-io#37 can then drop its empty-result check and widen its tiny-face test to every method." | manual: `develop.yml` deploys `1.7.0-SNAPSHOT` when the PR is merged into `develop`; check that run. The full build must pass first | Task 8 | none |
| 5 | derived: 3D ear clipping of concave polygons on arbitrary planes never returns triangles outside the polygon | unit tests `Polygon3DTest`, `VanGoghTriangulator3DTest` | Task 2, Task 4 | text |

## Current code state

Java 21, Maven, single module. Sources in `src/main/java/com/irurueta/geometry/`, tests in
`src/test/java/com/irurueta/geometry/`. Conventions are in `CLAUDE.md` (member order by visibility, `final var`, no
Hungarian notation, package-private tests named `method_whenCondition_expectedResult`, no `volatile`).

- `VanGoghTriangulator2D`: private static `internalTriangulate(verticesCopy, indices, originalVertices)` (all overloads end
  there) and private static `isEar(Triangle2D, List<Point2D>)`. Uses `triangle.isInside(p)` (absolute `1e-9`),
  `triangleVertices.contains(p)` (absolute `1e-10`), `areVerticesClockwise()` (`0.0`) and `areVerticesColinear()` (absolute
  `1e-9`). The final triangle is dropped when colinear, so 3 colinear vertices return an empty list.
- `VanGoghTriangulator3D`: same loop. `isEar(Triangle3D, List<Point3D>)` and `isPolygonOrientationReversed(...)` are public
  static. The orientation goes through `Polygon3D.getAngleBetweenPolygons(v1, v2)`, which throws
  `CoincidentPointsException` when the normal norm is below an absolute `1e-9`.
- `Polygon3D`: public `getAngleBetweenPolygons(List, List, double threshold)` already accepts a threshold; private
  `getAngleBetweenOrientations(double[], double[])` has the unclamped `acos`.
- `DelaunayTriangulator2D`: package-private `RELATIVE_TOLERANCE = 1e-12` and `minArea(double[] x, double[] y)`
  (`RELATIVE_TOLERANCE * scale * scale`, `scale` = longest bounding box side).
- `ConstrainedDelaunayTriangulator2D`: ear clipping with `VanGoghTriangulator2D`, then `flip(...)`/`tryFlip(...)`, which
  flips when `DelaunayEngine.inCircle(...) > 0`. `DelaunayTriangulator2D` also calls `flip`.
- `AutomaticTriangulator2D`/`3D`, `ConvexHullTriangulator3D`, `AlphaShapeTriangulator2D`/`3D`, `CoconeTriangulator3D` and
  `ConstrainedDelaunayTriangulator3D` delegate polygons to the classes above: they need no change.
- Docs: `docs/modules/ROOT/pages/triangles-polygons.adoc` (sections "Triangulation: ear clipping" and "Constrained
  variant"), `docs/modules/ROOT/pages/whats-new.adoc`, `CHANGELOG.md`.

The irurueta dependencies offer nothing to reuse here: these are bounding box tolerances of geometry points, and the
relative tolerance already exists in this library.

Validated beforehand: a prototype of Tasks 1 to 5 passed the 552 existing triangulation, polygon and Voronoi tests, with no
exceptions or invalid triangles in the stress test.

## Implementation steps

### Group 1 — Building blocks

Parallelizable: yes

- [x] **Task 1. Make the relative tolerance helper work in 2D and 3D** _(java)_
  - Done: size/minArea in DelaunayTriangulator2D, 9 tests in DelaunayTriangulator2DTest; full build (tests, Checkstyle, PMD, CPD, SpotBugs) clean, new code fully covered.
  - [x] Task 1.1. In `DelaunayTriangulator2D.java` add package-private
        `static double size(final double[]... coordinates)`: the longest side of the axis-aligned bounding box, one array per
        axis. Use `Math.min`/`Math.max` so that `NaN` propagates. Move the loop of `minArea` there.
  - [x] Task 1.2. Change `minArea(double[] x, double[] y)` to `minArea(final double[]... coordinates)`, returning
        `RELATIVE_TOLERANCE * size * size`. Existing `minArea(x, y)` calls compile unchanged. Update its Javadoc.
  - [x] Task 1.3. In `DelaunayTriangulator2DTest` test `size` and `minArea` with 2 and 3 axes, a translated polygon, scales
        `1e-6`/`1e6`, coincident points (`0.0`) and a `NaN` coordinate.
- [x] **Task 2. Clamp the cosine in `Polygon3D.getAngleBetweenOrientations`** _(java)_
  - Done: clamp in Polygon3D, 2 tests in Polygon3DTest (10000 random planes, seed 12345; verified they fail without the clamp); full build clean.
  - [x] Task 2.1. In `Polygon3D.java` return `Math.acos(Math.max(-1.0, Math.min(1.0, dotProduct)))`, with a comment saying
        that rounding can push the dot product of parallel normals out of `[-1, 1]`, which made `acos` return `NaN`.
  - [x] Task 2.2. In `Polygon3DTest` add tests over many random planes (fixed seed) asserting that the angle between a
        polygon and itself is `0` and between a polygon and its reverse is `PI`, never `NaN`. Check that the test fails
        without the clamp.

### Group 2 — Relative tolerances in the triangulators

Parallelizable: yes

- [x] **Task 3. Scale-invariant ear test and degenerate polygon check in `VanGoghTriangulator2D`** _(java)_
  - Done: VanGoghTriangulator2D + 11 tests in VanGoghTriangulator2DTest (line coverage 96%, branch 89%); full `mvn clean verify` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc) clean.
  - [x] Task 3.1. In `internalTriangulate` compute once, from the original vertices, `size` (Task 1.1), `areaTolerance`
        (`minArea`) and `distanceTolerance = RELATIVE_TOLERANCE * size`. Read inhomogeneous coordinates directly; do not use
        `readCoordinates`.
  - [x] Task 3.2. Pass both tolerances to the private `isEar`: use `triangle.isInside(testPoint, areaTolerance)` and
        `triangle.areVerticesClockwise(-areaTolerance)`, and replace `triangleVertices.contains(testPoint)` with a private
        helper that is true for the same instance or when every inhomogeneous coordinate differs at most
        `distanceTolerance`. Do not use `equals(point, threshold)`: for two homogeneous points it compares normalized
        homogeneous coordinates, which is not a distance.
  - [x] Task 3.3. Use `triangle.areVerticesColinear(areaTolerance)` for the final triangle. Then throw
        `TriangulatorException("degenerate polygon")` when no resulting triangle has `area > areaTolerance`. Written this
        way, `NaN` areas also throw. This covers 3 colinear vertices and polygons with all vertices coincident.
  - [x] Task 3.4. Document in the class Javadoc the tolerance (formula, value, what `L` is, scale invariance) and the
        degenerate polygon rule.
  - [x] Task 3.5. In `VanGoghTriangulator2DTest` add tests for: 3 colinear vertices through the four overloads (also
        colinear with rounding, e.g. `(0.1,0.1),(0.2,0.2),(0.3,0.3)`, and at scales `1e-6`/`1e6`); 4 colinear and 4
        coincident vertices; the `2e-6` square of the issue; a concave polygon at scales `1e-11`, `1e-6`, `1e6`, `1e11`; a
        thin valid triangle of area below `1e-9`; a square with a vertex in the middle of a side, which still covers the
        polygon; homogeneous points; a non-finite vertex.
- [x] **Task 4. Scale-invariant ear test and degenerate polygon check in `VanGoghTriangulator3D`** _(java)_
  - Done: VanGoghTriangulator3D + 11 tests in VanGoghTriangulator3DTest (line coverage 94%, branch 89%); random-plane regression test verified to fail without the Polygon3D clamp; full verify clean.
  - [x] Task 4.1. Apply Task 3.1 to 3.3 with three axes.
  - [x] Task 4.2. Keep public `isEar(Triangle3D, List<Point3D>)` as a delegate computing the tolerances from
        `polygonVertices`, and add a `private static` overload receiving them, placed in the private band (Checkstyle
        `MethodVisibilityOrder`). In it, compute the orientation with
        `isOrientationReversed(Polygon3D.getAngleBetweenPolygons(triangleVertices, polygonVertices, areaTolerance))`.
        The triangulation loop calls the private overload with the tolerances of the original polygon.
  - [x] Task 4.3. Keep `isPolygonOrientationReversed` and `isOrientationReversed` as they are.
  - [x] Task 4.4. Same Javadoc as Task 3.4 in the class, and a note in `isEar`.
  - [x] Task 4.5. In `VanGoghTriangulator3DTest` add the tests of Task 3.5 on an arbitrary plane, plus a regression test of
        random concave polygons on random planes (fixed seed) checking that the triangle areas add up to the polygon area.
        Check that this last one fails without Task 2. Include a public `isEar` test with a tiny polygon.
- [x] **Task 5. Do not flip co-circular ties in `ConstrainedDelaunayTriangulator2D`** _(java)_
  - Done: ConstrainedDelaunayTriangulator2D + 3 tests in ConstrainedDelaunayTriangulator2DTest (line coverage 98%, branch 92%); regular polygon test verified to fail without the tolerance; full verify clean.
  - [x] Task 5.1. In `tryFlip` replace `inCircle(...) <= 0.0` with `inCircle(...) <= tolerance`, where
        `tolerance = RELATIVE_TOLERANCE * d^4` and `d` is the largest distance from `b` to `i`, `j` and `a`. Compute it in a
        private static helper using squared distances. Comment why it is local and not relative to the polygon.
  - [x] Task 5.2. Document it in the class Javadoc.
  - [x] Task 5.3. In `ConstrainedDelaunayTriangulator2DTest` check that a regular polygon gets no flips (same result as ear
        clipping) and that a non-Delaunay edge between points much closer together than the polygon size is still flipped.

### Group 3 — Every method at every scale

Parallelizable: yes

- [x] **Task 6. Cross-method scale invariance tests** _(java)_
  - [x] Task 6.1. In `Triangulator2DTest` add a test parameterized over `TriangulatorMethod` that triangulates
        `Polygon2D` polygons at scales `1`, `1e-6` and `1e6` and asserts the same set of index triangles (ignoring order) and
        that the areas add up to the polygon area. Polygons: a square, an irregular convex hexagon, and L, U and irregular
        concave shapes, e.g. `{0,0},{4,0.3},{3.1,1.2},{4.2,3.7},{1.9,2.1},{0.4,3.3}`.
  - [x] Task 6.2. Same in `Triangulator3DTest`, on an arbitrary plane with the existing `toArbitraryPlane` helper. If a
        polygon with co-circular vertices differs for `DELAUNAY_TRIANGULATOR` or `AUTOMATIC_TRIANGULATOR`, compare areas
        only for that case and say why in a comment; never loosen the comparison for polygons without ties.
  - [x] Task 6.3. In both classes add a parameterized test that 3 colinear vertices throw `TriangulatorException` for every
        method, with the list and polygon overloads.
  - Done: tests in Triangulator2DTest and Triangulator3DTest (`triangulate_whenPolygonIsScaled_returnsSameTrianglesAtEveryScale`, `triangulate_whenThreeColinearVertices_throwsTriangulatorException`, each over all 7 methods). `mvn clean verify`: 6750 tests pass, 0 Checkstyle violations, BUILD SUCCESS. No tie fallback was needed (full index-set equality at every scale for every method).

### Group 4 — Documentation and final validation

Parallelizable: no — Task 8 validates the result of Task 7

- [x] **Task 7. Documentation**
  - [x] Task 7.1. Run `/iru-update-docs` for `docs/modules/ROOT/pages/triangles-polygons.adoc`: in "Triangulation: ear
        clipping" describe the tolerances with their formula, the vertex matching rule, the orientation test, the final
        triangle rule and the exception for degenerate polygons (the current text says `equals`, stem:[A_s\ge0] and "added
        unless colinear"), and the same for the 3D paragraph. In "Constrained variant" update the flip condition. Document
        the limit on co-circular ties for the Delaunay and automatic methods.
  - [x] Task 7.2. Add the fix to `whats-new.adoc` (Unreleased) and to `CHANGELOG.md` (`[Unreleased]`, `### Fixed`),
        referencing #111 and including the behaviour change of `Polygon2D`/`Polygon3D` with 3 colinear vertices.
- [x] **Task 8. Full validation**
  - [x] Task 8.1. Run `mvn clean install` through the `iru-gate-runner` agent: tests, Checkstyle, PMD, CPD, SpotBugs and
        Javadoc must pass, with at least 80 % coverage of changed code. CPD may flag the 2D and 3D versions: extract shared
        code rather than adding an exclusion where possible.
  - [x] Task 8.2. Run `mvn javadoc:javadoc -Dshow=private` to check private members.
  - [x] Task 8.3. Restore the generated file with
        `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
