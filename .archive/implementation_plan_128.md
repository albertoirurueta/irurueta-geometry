# Implementation Plan

## Task summary

`ConvexHullTriangulator3D.triangulate` returns an empty list without an exception for points that are nearly, but not
exactly, coplanar. The cause is in `DelaunayTetrahedralizer3D`, which can return no tetrahedra for them. After this change
the tetrahedralizer never returns an empty result: it returns the Delaunay tetrahedralization or throws, so the hull of
nearly coplanar points is a closed surface.

Source: GitHub issue #128
Base branch: develop
Evidence: none

Choices made on the user's behalf (challenge them in review):
- **Repair, not only detect** (as in #126). Reporting an empty result as coplanar would be a smaller change, but the hull
  would jump from a closed surface to a flat one at a height that depends on the points (between 1e-3 and 1e-6).
- **Fix `DelaunayTetrahedralizer3D`, not `ConvexHullTriangulator3D`**: `AlphaShapeTriangulator3D`, `VoronoiDiagram3D` and
  `CoconeTriangulator3D` fail in the same range for the same reason.
- **Second algorithm: gift wrapping from a single Delaunay tetrahedron with exact predicates.** It needs no
  super-tetrahedron, so it cannot lose tetrahedra to it. Ties of cospherical points are broken with a symbolic
  perturbation, without which a prototype did not finish for a regular grid.
- **It only runs when the engine and the hull repair give no tetrahedra**, so results that are not empty today do not
  change. It costs the number of tetrahedra times the number of points.
- *Not changed*: points within the existing coplanarity tolerance (`RELATIVE_TOLERANCE`) still use the flat fallback, and
  some clouds (9 of 60 with 100 points and height 1e-8) still throw `TriangulatorException`, which the issue accepts.
- *No public API changes*.
- *irurueta dependencies*: `RobustPredicates` (`orientSign`, `inSphereSign`) of irurueta-algebra is reused. None of them has
  a tetrahedralization. `DelaunayTriangulatorND` of this library was measured as an alternative and rejected: it throws
  `DegeneratePointsException` for the same points.

The approach was prototyped outside the repository. With heights from 1e-3 to 1e-12, random clouds of 5, 10, 30 and 100
points (also rotated) always gave a closed convex hull with the volume of the tetrahedra; so did regular grids, two-layer
grids and rings with heights from 0.1 to 1e-13. It took less than 0.1 s for 100 points.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The example does not return an empty list for any `h` between 0.1 and 1e-13." | unit test `ConvexHullTriangulator3DTest` | Task 1, Task 3.1 | text |
| 2 | "The other users of the tetrahedralization (`AlphaShapeTriangulator3D`, `CoconeTriangulator3D`) are checked with the same points." | unit tests `AlphaShapeTriangulator3DTest`, `CoconeTriangulator3DTest` | Task 4, Task 5 | text |
| 3 | "`triangulation-convex-hull.adoc` is updated." | `/iru-update-docs`, manual: read the page | Task 7 | none |
| 4 | derived: the tetrahedralizer never returns an empty result | unit test `DelaunayTetrahedralizer3DTest` | Task 1.6, Task 2 | text |

## Current code state

Java 21, Maven, single module `java-library`. Classes are in `src/main/java/com/irurueta/geometry/`.

- `DelaunayTetrahedralizer3D.tetrahedralize(points, indices)` merges duplicates (arrays `ux`, `uy`, `uz`), throws
  `CoplanarPointsException` if `areCoplanar`, runs `DelaunayEngine3D`, keeps the tetrahedra that do not use the
  super-tetrahedron and whose determinant is above `tolerance`, calls `repairHull` and then `buildNeighbours`.
- `DelaunayEngine3D` uses a finite super-tetrahedron (`BIG_SCALE = 1000`). Nearly flat tetrahedra have huge circumspheres
  that contain its vertices, so all of them can be lost.
- `repairHull` completes boundary faces of existing tetrahedra. Without any, it does nothing: this is the defect.
- Callers: `ConvexHullTriangulator3D.tetrahedralizeVolume` (also used by `AlphaShapeTriangulator3D`) maps
  `CoplanarPointsException` to null, which selects the flat `DelaunayTriangulator3D`; `VoronoiDiagram3D` (used by
  `CoconeTriangulator3D`) maps it to the planar diagram, and an empty result to "site not covered by the tetrahedralization".
- Measured today with the points of the issue, from `h = 1e-4` to `1e-12`: empty hull; `AlphaShapeTriangulator3D` with an
  infinite alpha throws; `CoconeTriangulator3D` throws because `VoronoiDiagram3D` does. At `1e-13` all use the flat fallback.
- With the prototype: the hull and the infinite alpha shape are closed surfaces of 4 triangles and `VoronoiDiagram3D` is
  built. `CoconeTriangulator3D` and the automatic alpha throw a `TriangulatorException` that explains the reason ("no surface
  can be reconstructed from the points", "no tetrahedron has a circumradius..."), as they already do with `h = 0.1`.
- `RobustPredicates.orientSign(double[] points, int d)` and `inSphereSign(double[] points, double[] q, int d)` take raw
  coordinates, are exact, and have the sign conventions of `DelaunayEngine3D.orient3D` and `inSphere` (positive inside for
  a positively oriented simplex). See their use in `DelaunayTriangulatorND.Geometry`.
- Test helpers: `ConvexHullTriangulator3DTest` has `assertClosedSurface`, `assertEuler`, `assertAllPointsBehindFaces`,
  `signedVolume`, `randomCloud`; `DelaunayTetrahedralizer3DTest` has `assertValid`, `volume`, `grid`, `point` (their
  tolerances are absolute: too weak for flat clouds).
- Docs in `docs/modules/ROOT/pages/` that describe the defect or the repair: `triangulation-convex-hull.adoc`
  ("Nearly coplanar inputs" paragraph, mermaid diagram, steps, degenerate inputs table) and `voronoi-diagrams.adoc`
  (`#hull-repair`).

## Implementation steps

### Group 1 (Parallelizable: no — Task 2 tests the code of Task 1)

- [x] Task 1. Never return an empty tetrahedralization _(java)_ — `DelaunayGiftWrapper3D` added (98.9% line, 95.8% branch coverage), `DelaunayTetrahedralizer3D`, `DelaunayEngine3D`, `ConvexHullTriangulator3D` updated; `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, Javadoc) clean.
  - [x] Task 1.1. Create the package-private `final class DelaunayGiftWrapper3D` in `DelaunayGiftWrapper3D.java`, with the
    license header and complete Javadoc (including private members): what it does, why the engine cannot be used, its cost,
    the thread-safety note, and links to the bibliography entries used by `DelaunayTetrahedralizer3D`. API:
    ```java
    DelaunayGiftWrapper3D(double[] x, double[] y, double[] z)   // distinct points
    List<int[]> tetrahedralize() throws TriangulatorException   // positively oriented tetrahedra
    ```
  - [x] Task 1.2. Add the predicates, reusing buffers: `orientSign(a, b, c, d)` with `RobustPredicates.orientSign(points, 3)`,
    and `isInside(a, b, c, d, orientation, p)`, the sign of `orientation * RobustPredicates.inSphereSign(points, q, 3)`.
    When that sign is zero (cospherical points), break the tie with a symbolic perturbation that raises the lift of the
    point with the lowest index first: go through the five points in ascending index; for `p` itself the answer is
    "outside"; for a vertex `v` of the tetrahedron take `orientation * orientSign(tetrahedron with v replaced by p)`:
    positive is "inside", negative is "outside", zero continues with the next index. Explain in the Javadoc why a
    consistent rule is needed (otherwise neighbouring tetrahedra may overlap and the wrapping does not end)
  - [x] Task 1.3. Add `wrap(a, b, c, side)`: among the points whose `orientSign(a, b, c, p)` is `side`, the one whose
    circumsphere with the face contains no other of them (-1 if there are none, so that the face is on the hull). There is
    no tolerance here
  - [x] Task 1.4. Add the seed: `a` = point 0 and `b` = its nearest point, whose edge is always in the Delaunay
    tetrahedralization (the sphere with that diameter contains no other point). Go through the other points `c` by
    ascending circumradius of `(a, b, c)`, ignoring infinite or NaN ones; for each, `d = wrap(a, b, c, side)` on either side
    that has points, and accept the first tetrahedron whose circumsphere contains no point according to `isInside`.
    Throw `TriangulatorException` if there is none
  - [x] Task 1.5. Grow from the seed with a queue of boundary faces, as `repairHull` does: wrap each pending face on the side
    opposite to its tetrahedron, until every boundary face is on the hull. Reuse `toggleFaces`, `faceKey` and `FaceKey` of
    `DelaunayTetrahedralizer3D` (make them package-private; CPD fails the build on duplicated code). Limit the number of
    steps with `MAX_REPAIR_STEPS_PER_POINT` and throw `TriangulatorException` if it is exceeded
  - [x] Task 1.6. In `DelaunayTetrahedralizer3D.tetrahedralize`, after `repairHull`:
    ```java
    if (tetrahedra.isEmpty()) {
        // nearly coplanar points: every tetrahedron was lost to the super-tetrahedron, so there was nothing to repair
        tetrahedra.addAll(new DelaunayGiftWrapper3D(ux, uy, uz).tetrahedralize());
    }
    ```
    The tetrahedra must not be filtered by `tolerance` afterwards. Extract a helper if PMD complains about the length
  - [x] Task 1.7. Update the Javadoc of `DelaunayTetrahedralizer3D` (class, both `tetrahedralize` methods and `repairHull`),
    of `DelaunayEngine3D` if it states who restores missing tetrahedra, and of `ConvexHullTriangulator3D` (nearly coplanar
    points give a closed, very thin hull; only those within the tolerance use the flat fallback)
- [x] Task 2. Test the tetrahedralizer _(java)_ — `DelaunayGiftWrapper3DTest` (new, ~1.5 s) and `DelaunayTetrahedralizer3DTest`; full suite 7777 tests pass.
  - [x] Task 2.1. In `DelaunayTetrahedralizer3DTest`: the points of the issue with `h` from 1e-3 to 1e-12 are not empty and
    the volume of the tetrahedra is the volume of the hull, with a tolerance relative to it
  - [x] Task 2.2. Add `DelaunayGiftWrapper3DTest`. With heights 1e-3, 1e-5, 1e-7, 1e-9, 1e-11 and fixed seeds: random clouds
    of 5, 10, 30 and 100 points, also rotated. Check with `RobustPredicates` that every tetrahedron is positively oriented,
    that no point is strictly inside a circumsphere, that no face is shared by more than two tetrahedra and that no point is
    strictly outside of a boundary face
  - [x] Task 2.3. Cospherical inputs, with the same checks: a 5 x 5 grid with alternating heights, two parallel 4 x 4 layers, and
    two parallel rings of 20 points
  - [x] Task 2.4. Four points give a single tetrahedron; exactly coplanar and colinear points throw `TriangulatorException`
  - [x] Task 2.5. Run both classes through the `iru-gate-runner` agent (`Skill({skill: "iru-java-test", args: "<class>"})`).
    Keep each test class within a few seconds

### Group 2 (Parallelizable: yes)

- [x] Task 3. Test `ConvexHullTriangulator3D` _(java)_ — 3 tests added in ConvexHullTriangulator3DTest (~0.1 s); full `mvn clean install` with quality gates clean.
  - [x] Task 3.1. In `ConvexHullTriangulator3DTest`, the points of the issue for every power of ten of `h` from 0.1 to 1e-13,
    with and without indices: never empty; a closed surface of 4 triangles down to 1e-12 (Euler, outward, no point in front
    of a face), and the result of `DelaunayTriangulator3D` at 1e-13
  - [x] Task 3.2. The unit square with a fifth point at height `h` above its centre (the pyramid of the documentation page):
    6 triangles from 1e-3 to 1e-11, and 4 flat ones at 1e-12 and 1e-13
  - [x] Task 3.3. Random clouds of 30 points with heights 1e-6, 1e-9 and 1e-11: closed surfaces with a positive volume
- [x] Task 4. Test `AlphaShapeTriangulator3D` _(java)_ — 1 test added in AlphaShapeTriangulator3DTest; gates clean.
  - [x] Task 4.1. In `AlphaShapeTriangulator3DTest`, with the points of the issue from 0.1 to 1e-12, an infinite alpha returns the
    faces of the convex hull; the automatic alpha throws `TriangulatorException`; at 1e-13 both return the flat fallback
- [x] Task 5. Test `CoconeTriangulator3D` and `VoronoiDiagram3D` _(java)_ — 1 test each in CoconeTriangulator3DTest and VoronoiDiagram3DTest; gates clean.
  - [x] Task 5.1. In `CoconeTriangulator3DTest`, with the points of the issue from 0.1 to 1e-12, `TriangulatorException` is thrown
    (five points do not sample a surface) and its cause is not a `VoronoiException`; at 1e-13 the flat fallback is returned
  - [x] Task 5.2. In `VoronoiDiagram3DTest`, the diagram of those points is built without `VoronoiException` and is not planar
    down to 1e-12

### Group 3 (Parallelizable: yes)

- [x] Task 6. Run all the checks
  - [x] Task 6.1. `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs and Javadoc) and
    `mvn javadoc:javadoc -Dshow=private`, through the `iru-gate-runner` agent, and restore
    `src/main/resources/com/irurueta/geometry/build-info.properties`
- [x] Task 7. Update the documentation pages with `/iru-update-docs` (target: antora)
  - [x] Task 7.1. `triangulation-convex-hull.adoc`: rewrite the "Nearly coplanar inputs" paragraph (no longer a defect; what is
    done, the heights of the pyramid measured again with the library, when the flat fallback is used, and remove the advice
    to check `isEmpty()`), and update the diagram, the steps and the degenerate inputs table
  - [x] Task 7.2. `voronoi-diagrams.adoc#hull-repair`: explain the second algorithm, its cost and the tie rule
  - [x] Task 7.3. `triangulation-alpha-shapes.adoc` and `triangulation-cocone.adoc`: one sentence each on nearly coplanar points,
    where degenerate inputs are described
  - [x] Task 7.4. `whats-new.adoc`: an entry for #128 under "Unreleased", in the style of the one for #126
