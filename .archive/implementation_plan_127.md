# Implementation Plan

## Task summary

`VanGoghTriangulator2D` (the default method of `Polygon2D`) only works for counterclockwise polygons. A clockwise one
usually throws `TriangulatorException`, but some are triangulated wrongly without an exception: the quad
`(0,0),(0,4),(1,1),(4,0)`, of area 4, gives triangles with a total area of 12, so `Polygon2D.isInside` is wrong too.
Besides, a colinear corner can be clipped as an ear and returned as a triangle of area 0.

Source: GitHub issue #127
Base branch: develop
Evidence: none

Choices made with the user:
- **Clockwise polygons are always triangulated correctly**: the working copy of the list is reversed when the signed
  area is negative. Triangles are counterclockwise and indices refer to the order given by the caller (same contract as
  `ConstrainedDelaunayTriangulator2D`).
- **Zero-area triangles are never returned**: a flat corner is not an ear (as in 3D).

Choices made on the user's behalf (challenge them in review):
- *Only flat corners left* (it happens with repeated vertices, e.g. the remaining list `a, a, b, b`): when a scan finds no
  ear, one flat corner is removed **without** emitting a triangle, instead of throwing. Without this, polygons with
  repeated vertices that work today would start failing. They now give fewer than n - 2 triangles.
- *Duplicated reversal code is removed*: `ConstrainedDelaunayTriangulator2D.earClip` and
  `AutomaticTriangulator2D.triangulateWithVanGogh`/`isClockwise` reverse the list themselves. The second one only did it
  after an exception, so it could also return the silent wrong result. Both now just call `VanGoghTriangulator2D`.
- *Signed area*: reuse the shoelace code of `Polygon2D.getSignedArea()` (relative to the first vertex, accurate far from
  the origin) through a new package-private static `Polygon2D.signedArea(List<Point2D>)`. No irurueta dependency has it.
- *Self-intersecting polygons stay outside the contract*, and the orientation of the final triangle is not checked (a
  simple counterclockwise polygon cannot leave a clockwise one). One with a negative signed area is now reversed, so some
  that were accepted (with a meaningless result) now throw, e.g. `(1,1),(3,1),(3,2),(2,0),(1,3),(2,2)`.
- `VanGoghTriangulator3D` does not change: its orientation test is already relative to the polygon.
- No public API changes.

The approach was prototyped outside the repository: no wrong areas, exceptions nor zero-area triangles in about 24,000
random polygons (star-shaped, with flat vertices, far from the origin, histograms) in both orientations, with and without
repeated vertices. Of 526 related tests only two failed, and both check the old behaviour (Task 4.2).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The quad above no longer gives a wrong result. The chosen behaviour is documented in the Javadoc." | unit tests `VanGoghTriangulator2DTest`, `Polygon2DTest`; Javadoc build | Task 2.1, Task 2.3, Task 2.4, Task 2.6 | text |
| 2 | "A test with random clockwise simple polygons checks that no wrong area is returned." | unit test `VanGoghTriangulator2DTest` | Task 2.5 | text |
| 3 | "Decide whether colinear corners can give zero-area triangles, and test it." | unit test `VanGoghTriangulator2DTest` | Task 2.2, Task 2.4, Task 2.5 | text |
| 4 | "`triangulation-ear-clipping.adoc` is updated." | `/iru-update-docs`, manual: read the page | Task 5, Task 6 | none |
| 5 | derived: the constrained and automatic methods give the same results for simple polygons | unit tests `ConstrainedDelaunayTriangulator2DTest`, `AutomaticTriangulator2DTest` | Task 3, Task 4 | text |

## Current code state

All classes are in `src/main/java/com/irurueta/geometry/` (Java 21, Maven, single module `java-library`).

- `VanGoghTriangulator2D.internalTriangulate(verticesCopy, indices, originalVertices)`: never checks the orientation.
  `isEar` rejects a corner only when `triangle.areVerticesClockwise(-areaTolerance)`, so a flat corner passes. It tests
  this inside the loop over the other vertices, so it is skipped when all of them match a vertex of the triangle.
  `computeIndices` matches vertices by identity against the original list, so it stays right when the copy is reversed.
- `Polygon2D.getSignedArea()`: shoelace formula relative to the first vertex. `Polygon2D.triangulate()` calls the list
  overload.
- `ConstrainedDelaunayTriangulator2D.earClip(vertices, x, y)`: computes a shoelace sum, reverses and maps indices back.
- `AutomaticTriangulator2D.triangulateWithVanGogh`/`isClockwise`: reverses only if ear clipping throws.
- Tests: `VanGoghTriangulator2DTest`, `Polygon2DTest`, `Triangulator2DTest` (skips clockwise shapes for
  `VAN_GOGH_TRIANGULATOR`), `AutomaticTriangulator2DTest`, `ConstrainedDelaunayTriangulator2DTest`.
- Docs in `docs/modules/ROOT/pages/` that describe the old behaviour: `triangulation-ear-clipping.adoc`,
  `triangulation.adoc`, `triangulation-constrained-delaunay.adoc`, `triangulation-automatic.adoc`.

## Implementation steps

### Group 1 (Parallelizable: no — Task 2 uses the method added by Task 1)

- [x] Task 1 (Polygon2D 99% lines, quality gates clean). Share the signed area of a list of vertices _(java)_
  - [x] Task 1.1. In `Polygon2D.java`, move the body of `getSignedArea()` to a package-private
    `static double signedArea(final List<Point2D> vertices)` (documented, requires at least 3 vertices) and make
    `getSignedArea()` return `signedArea(vertices)`. Place it in the package-private band, before private members
- [x] Task 2 (VanGoghTriangulator2D 95% lines, 88% branches, tests in VanGoghTriangulator2DTest/Polygon2DTest/Triangulator2DTest, no new Checkstyle/PMD/SpotBugs issues; AutomaticTriangulator2DTest's two old-behaviour tests fail until Task 4.2). Fix `VanGoghTriangulator2D` _(java)_
  - [x] Task 2.1. In `internalTriangulate`, after computing the tolerances, reverse the copy when the polygon is
    clockwise: `if (Polygon2D.signedArea(originalVertices) < 0.0) { Collections.reverse(verticesCopy); }`
  - [x] Task 2.2. In `isEar`, check the orientation once, before the loop, and reject flat corners:
    `if (triangle.areVerticesClockwise(areaTolerance) || triangle.areVerticesColinear(areaTolerance)) { return false; }`
    (i.e. the signed area must be greater than the tolerance; a single `getSignedArea() <= areaTolerance` is fine). Keep
    only the inside test in the loop. Non-finite coordinates must still end in `TriangulatorException`
  - [x] Task 2.3. When a scan makes no cut, remove one flat corner (`areVerticesColinear(areaTolerance)`) from the copy
    without emitting a triangle, in a private helper `removeFlatCorner(vertices, areaTolerance)` returning whether it
    removed one; throw `TriangulatorException` only if it returns false
  - [x] Task 2.4. Update the class Javadoc and the one of `isEar`: both orientations are accepted, triangles are
    counterclockwise, indices refer to the original order, flat corners are never ears, no zero-area triangles, and
    repeated vertices give fewer than n - 2 triangles
  - [x] Task 2.5. Add tests to `VanGoghTriangulator2DTest` (names `triangulate_when..._...`):
    - the quad of the issue, through the four overloads: total area 4, counterclockwise triangles, matching indices
    - a clockwise triangle: one counterclockwise triangle with the right indices
    - random clockwise simple polygons (star-shaped around the origin, sorted angles with gaps below pi, random radii;
      a few hundred iterations): total area equal to `Polygon2D.getArea()`, n - 2 triangles, centroids inside, and
      matching indices; also with random vertices added in the middle of the sides, where every triangle must have an
      area above the tolerance. A wrong area must fail the test, never be skipped
    - the square `(1,0),(2,0),(2,2),(0,2),(0,0)` starting at every vertex, in both orientations: 3 triangles, total area
      4, none of zero area
    - repeated vertices `(0,0),(1,0),(1,0),(1,1),(0,1)` and all vertices repeated: total area 1, none of zero area
    - colinear polygons with more than 3 vertices still throw, and a small clockwise square far from the origin works
  - [x] Task 2.6. Add tests to `Polygon2DTest`: for the quad of the issue, `isInside` is false for `(2,2)` (outside, in
    the wrong triangles) and true for `(0.5,0.5)`. In `Triangulator2DTest`, remove the exception that skips clockwise
    shapes for `VAN_GOGH_TRIANGULATOR` and its comment

### Group 2 (Parallelizable: yes)

- [x] Task 3. Remove the reversal of `ConstrainedDelaunayTriangulator2D` _(java)_  <!-- done: ConstrainedDelaunayTriangulator2D 98% lines, 90% branches; ConstrainedDelaunayTriangulator2DTest +1 test; full verify passes (7750 tests), no new Checkstyle/PMD/SpotBugs issues -->
  - [x] Task 3.1. Replace `earClip` by a direct call to `earTriangulator.triangulate(vertices, earIndices)` in
    `triangulate(vertices, indices)`, and keep the step that orients the triangles only if still needed. Remove unused
    code and imports, and update the Javadoc if it mentions the reversal
  - [x] Task 3.2. Check that `ConstrainedDelaunayTriangulator2DTest` passes unchanged, and add a test with the square
    `(1,0),(2,0),(2,2),(0,2),(0,0)` in both orientations without zero-area triangles
- [x] Task 4. Remove the reversal of `AutomaticTriangulator2D` _(java)_  <!-- done: AutomaticTriangulator2D 98% lines, 96% branches; AutomaticTriangulatorTest updated; full verify passes (7750 tests), no new Checkstyle/PMD/SpotBugs issues -->
  - [x] Task 4.1. Remove `triangulateWithVanGogh` and `isClockwise`; the `catch` returns
    `vanGoghTriangulator.triangulate(vertices, indices)`. Update the class Javadoc and unused imports
  - [x] Task 4.2. Update `AutomaticTriangulator2DTest`: replace the two `triangulateWithVanGogh_...` tests by one that
    checks the clockwise L shape through `triangulate` (area, indices), and change
    `triangulate_whenConstrainedFails_fallsBackToVanGogh` to check that the self-intersecting polygon, now rejected by
    ear clipping as well, throws `TriangulatorException` (rename it accordingly)

### Group 3 (Parallelizable: yes)

- [x] Task 5. Update the documentation pages with `/iru-update-docs` (target: antora)
  - [x] Task 5.1. `triangulation-ear-clipping.adoc`: "As implemented" steps, the mermaid diagram, "Orientation matters",
    "Colinear intermediate vertices", self-intersecting polygons, "Derivation of the ear test" (the signed area must be
    above the tolerance), number of triangles, the example and its printed output (clockwise input now gives 6
    triangles; run it), the "Orientation in 3D" paragraph and the table of degenerate inputs
  - [x] Task 5.2. `triangulation.adoc`: both tables, the two diagrams that say "counterclockwise", and the first warning
  - [x] Task 5.3. `triangulation-constrained-delaunay.adoc` (step 1, diagram, row of clockwise order, number of
    triangles) and `triangulation-automatic.adoc` (fallback and rows of clockwise and self-intersecting polygons)
- [x] Task 6. Add the change to `CHANGELOG.md` (`[Unreleased]`, `### Fixed`) and `whats-new.adoc`
  - [x] Task 6.1. Mention #127, the behaviour for clockwise polygons, the zero-area triangles, the smaller number of
    triangles with repeated vertices, and that some self-intersecting polygons now throw

Verification: after each group, run the affected tests through the `iru-gate-runner` agent. At the end run
`mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs, Javadoc) and `mvn javadoc:javadoc -Dshow=private`, and restore
`src/main/resources/com/irurueta/geometry/build-info.properties`.
