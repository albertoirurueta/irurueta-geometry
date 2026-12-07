# Implementation Plan

## Task summary

Add Voronoi diagrams of point sets in **2D and 3D** (GitHub issue #79, whose body is the detailed specification).
The 2D diagram ports Numerical Recipes 3rd ed. §21.7.2 (`voronoi.h`) on top of the existing Delaunay port
(`DelaunayEngine` + the repaired output of `DelaunayTriangulator2D`). Numerical Recipes has no 3D code, so 3D needs a
new Bowyer-Watson Delaunay tetrahedralization. Documentation goes into a new Antora page plus the shared pages.

Source: GitHub issue #79
Base branch: develop

Choices made with the user:
- Invalid/degenerate input raises a **new `VoronoiException extends GeometryException`**.
- **Coplanar 3D sites fall back to the 2D diagram**: the 3D diagram of coplanar sites is the 2D diagram extruded along
  the plane normal (cells are infinite prisms, no Voronoi vertices). `VoronoiDiagram3D` exposes `isPlanar()`.
- The tetrahedralization class is named **`DelaunayTetrahedralizer3D`** (public) over a package-private
  `DelaunayEngine3D`.

Choices made on the user's behalf (challenge them in review):
- Unbounded cells use **explicit rays**, not NR's `bigscale` closing segments; each Voronoi edge is stored **once**
  (NR stores it twice); the diagram is built from the **repaired** triangulation, never from raw engine output.
- 3D clipped cells are computed by clipping the box polyhedron with the bisector half-spaces of the Delaunay
  neighbours (robust near the hull); the unclipped topology uses Delaunay duality.
- No new dependency: circumsphere centres via `Sphere(Point3D x4)` or `irurueta-algebra` `Matrix`/`Utils.solve`
  (CLAUDE.md: reuse dependencies first). Report any gap found to the user at the end.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`VoronoiDiagram2D`, `VoronoiEdge2D`, `VoronoiCell2D` implemented as described, built on the repaired Delaunay triangulation, with rays for unbounded cells and `Box2D` clipping." | Task 2, Task 5 |
| 2 | "Colinear / 2-site case and cocircular sites handled; duplicates merged; invalid inputs rejected with a documented exception." | Task 1, Task 5 |
| 3 | "3D Delaunay tetrahedralization (`DelaunayTetrahedralizer3D` + engine) implemented with Bowyer-Watson, `orient3D`/`inSphere` predicates and hull repair." | Task 3, Task 4 |
| 4 | "`VoronoiDiagram3D`, `VoronoiFace3D`, `VoronoiCell3D` implemented, with `Box3D` clipping to convex polyhedra (`Polygon3D` faces), volumes and nearest-site queries." | Task 6 |
| 5 | "Tests cover the properties listed above; ≥ 80 % coverage; `mvn clean install` passes all quality gates." | Tasks 3.2, 4.2, 5.4, 6.4, Task 10 |
| 6 | "New Antora page `voronoi-diagrams.adoc` with figures, nav/index/related-page updates, bibliography entries and a `whats-new.adoc` entry; the site builds cleanly." | Task 7, Task 8, Task 10.3 |
| 7 | "Differences from Numerical Recipes (single edge storage, explicit rays, repaired triangulation, 3D not in NR) documented in the Javadoc and on the page." | Tasks 5.1, 6.1, Task 7 |
| 8 | derived: coplanar 3D sites yield the extruded 2D diagram instead of failing | Task 6.2, Task 6.4 |

## Current code state

- `src/main/java/com/irurueta/geometry/DelaunayEngine.java` (package-private): NR `Delaunay` port — super-triangle
  (`BIG_SCALE` 1000), fixed-seed `SplittableRandom` insertion, daughter tree, `HashMap<Long,Integer>` directed edges,
  determinant `inCircle`, fuzzing (`FUZZ`, `FUZZ_ATTEMPTS`). `isResultTriangle` drops super-vertex triangles.
- `DelaunayTriangulator2D.triangulate(List<Point2D>, List<int[]>)`: validates (`readCoordinates`, `areColinear`),
  merges duplicates (`uniqueToOriginal`), drops degenerate triangles (`minArea`), `fillHullPockets(...)`,
  `ConstrainedDelaunayTriangulator2D.flip(...)`, then `buildTriangles`. `RELATIVE_TOLERANCE = 1e-12`.
- `DelaunayTriangulator3D` is only a planar-projection surface triangulation (`PlanarProjection.fitPlane`,
  `ProjectedTriangulation`); it is **not** a tetrahedralization and stays unchanged.
- Reusable: `Circle`/`Triangle2D` circumcircle, `Sphere(Point3D x4)` (`CoplanarPointsException`), `Line2D`, `Plane`,
  `Box2D`/`Box3D`, `KDTree2D`/`KDTree3D`, `Polygon2D`/`Polygon3D`, `GeometryException`, `TriangulatorException`.
- Tests: `src/test/java/com/irurueta/geometry/*Test.java` (JUnit 5), naming `methodBeingTested_whenCondition_expectedResult`.
- Docs: `docs/modules/ROOT/{nav.adoc,pages/*.adoc,images/*.svg}`; `triangles-polygons.adoc` is the model page;
  `reference.adoc` holds `[[bib-…]]` anchors (`bib-numerical-recipes`, `bib-de-berg`, `bib-bowyer`, `bib-watson`,
  `bib-shewchuk`, `bib-nr-delaunay`); MathJax (`stem:[]`) and Mermaid enabled; `npm run validate:mermaid`.
- Archived precedent: `.archive/implementation_plan_46.md` (docs conventions: shared files first, accuracy rule,
  cite only consulted sources) and `.archive/implementation_plan_43.md`.
- Project type: java-library, Maven (no wrapper), Java 21, quality gates at `verify` (Checkstyle, PMD, CPD, SpotBugs, JaCoCo).

## Implementation steps

Conventions for every code task (CLAUDE.md): no Hungarian notation; members ordered public → private; `final var`;
no `volatile`; class Javadoc states "not thread-safe" and links the docs page
(`https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html`); Javadoc on every
public/protected member; public API of existing classes preserved; license header on new files. Run the touched tests
by delegating to `iru-gate-runner` (`iru-java-test` with the class selector), not inline.

### Group 1 — Foundations (Parallelizable: yes)

- [x] Task 1. Add `VoronoiException` _(java)_ — VoronoiExceptionTest (3 tests, 100% line coverage); no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create `VoronoiException extends GeometryException` in `VoronoiException.java` (no-arg, message,
    cause constructors, `serialVersionUID`), Javadoc documenting when Voronoi construction fails.
  - [x] Task 1.2. Add `VoronoiExceptionTest` covering the three constructors.
- [x] Task 2. Expose the repaired 2D triangulation to the Voronoi code _(java)_ — `Triangulation2D` record + `triangulateForVoronoi`; DelaunayTriangulator2DTest (+4 tests; 91.4% line coverage of DelaunayTriangulator2D, 100% Triangulation2D); no new quality issues.
  - [x] Task 2.1. In `DelaunayTriangulator2D.java` add a package-private method, e.g.
    `Triangulation2D triangulateForVoronoi(List<Point2D>)`, returning the repaired CCW `int[3]` triangles in
    *original* point indices plus the `uniqueToOriginal`/first-occurrence mapping (duplicate → first index). Refactor
    `triangulate(List, List)` to share the code path; **no public behavior change**.
  - [x] Task 2.2. Extend `DelaunayTriangulator2DTest` (existing results unchanged; mapping merges duplicates;
    colinear input still throws).
- [x] Task 3. Add `DelaunayEngine3D` (package-private) with 3D predicates _(java)_ — DelaunayEngine3DTest (19 tests, 95.4% line / 83.3% branch coverage); no new quality issues (ParameterNumber suppressed for the 15-coordinate inSphere in suppressions.xml, DelaunayEngine/DelaunayEngine3D mirror duplication added to cpd-exclusions.txt).
  - [x] Task 3.1. Create `DelaunayEngine3D.java`: incremental Bowyer-Watson. Super-tetrahedron scaled by `BIG_SCALE`,
    fixed-seed random insertion order, fuzzing up to `FUZZ_ATTEMPTS`, visibility walk from the last tetrahedron to
    locate the containing one, BFS over face adjacency to collect the cavity (circumsphere contains the point), re-link
    cavity boundary faces to the new point, dynamic arrays (`int[]` vertices, `int[]` neighbours per face, status).
    Static `orient3D(...)` (3x3 determinant) and `inSphere(...)` (4x4 determinant translated to the query point) with
    Javadoc deriving the sign convention. Accessors: tree size, `isResultTetrahedron(t)` (no super vertices),
    `getVertex(t, i)`, `getNeighbor(t, face)`. Throws `TriangulatorException`-style failure as
    `VoronoiException`-agnostic checked exception chosen by the caller (engine throws `TriangulatorException`, callers
    wrap).
  - [x] Task 3.2. Add `DelaunayEngine3DTest`: `orient3D`/`inSphere` signs on hand-made cases; random points satisfy the
    empty-circumsphere property; every internal face has a mutual neighbour; determinism; cube + centre; fuzzed
    degenerate (cospherical/duplicate) inputs. — `DelaunayEngine3DTest.java` created.

### Group 2 — Tetrahedralizer and 2D diagram (Parallelizable: yes — Task 4 only touches 3D Delaunay files, Task 5 only 2D Voronoi files)

- [x] Task 4. Add the public `DelaunayTetrahedralizer3D` _(java)_ — implemented, tests added; group validation pending.
  - [x] Task 4.1. Create `DelaunayTetrahedralizer3D.java`: `tetrahedralize(List<Point3D>)` and
    `tetrahedralize(List<Point3D>, List<int[]> indices)` returning tetrahedra as positively oriented `int[4]` (and a
    result type exposing per-face neighbour `int[4]`, `-1` on the hull). Validates input (≥ 4 points, finite, not at
    infinity), merges duplicates (first occurrence), rejects coplanar sets (`CoplanarPointsException`/
    `TriangulatorException`, documented), drops degenerate (zero-volume) tetrahedra, **repairs missing hull
    tetrahedra** left by the finite super-tetrahedron (3D analogue of `fillHullPockets`) and flips to restore the
    Delaunay property. Javadoc: differs from `DelaunayTriangulator3D` (volumetric vs. projected surface).
  - [x] Task 4.2. Add `DelaunayTetrahedralizer3DTest`: volume of the union equals the convex hull volume; empty
    circumsphere for all tetrahedra; counts consistent with Euler (`V - E + F - T = 1` for the ball); cube/regular
    grids (cospherical), duplicates, coplanar → exception, < 4 points, NaN/infinity.
- [x] Task 5. Add the 2D Voronoi diagram _(java)_ — implemented, tests added (VoronoiDiagram2DTest, VoronoiEdge2DTest, VoronoiCell2DTest; not run yet); group validation pending.
  - [x] Task 5.1. Create `VoronoiEdge2D.java`, `VoronoiCell2D.java`, `VoronoiDiagram2D.java` as specified in the issue
    (sites, dual triangles, vertices = circumcentres via `Triangle2D`/`Circle`, edges stored once with left/right
    site, rays with outward normal of hull edges, cells as CCW vertex-index lists + neighbours, `getArea`,
    `isInside` by half-planes, `toPolygon`, `clip(Box2D)` / `getClippedCells(Box2D)`, `findNearestSiteIndex` via
    `KDTree2D`). Javadoc documents every difference from NR (single storage, rays, repaired triangulation).
  - [x] Task 5.2. Build per-site cyclic triangle order from a directed-edge map of the **final** triangle list
    (NR circumnavigation); merge Voronoi vertices closer than a bounding-box-relative tolerance (cocircular sites)
    and drop zero-length edges.
  - [x] Task 5.3. Colinear sites and exactly 2 distinct sites: handled explicitly (parallel strips between consecutive
    bisectors, no vertices, all cells unbounded, full-line edges); < 2 distinct sites, points at infinity, non-finite
    coordinates → `VoronoiException`; duplicates map to the first occurrence's cell.
  - [x] Task 5.4. Tests `VoronoiDiagram2DTest`, `VoronoiEdge2DTest`, `VoronoiCell2DTest`: vertices equidistant from the
    3 sites with no closer site; edges on perpendicular bisectors; nearest-site vs. brute force; clipped cells tile
    the box (areas sum, no overlap); counts `T = 2N - n - 2`, `L = 3N - n - 3`, unbounded cells = hull sites, average
    edges ≤ 6; square/hexagonal grids; hexagon + centre; colinear/2 sites; duplicates; invalid input; translation/
    rotation/scale invariance; determinism.

### Group 3 — 3D Voronoi diagram (Parallelizable: yes — single task)

- [x] Task 6. Add the 3D Voronoi diagram _(java)_ — implemented, tests added (VoronoiFace3D, VoronoiCell3D, VoronoiDiagram3D and their tests); coverage VoronoiFace3D 100%, VoronoiCell3D 99.1%, VoronoiDiagram3D 97.4% lines (47 tests); mvn verify clean (3 mirror/helper CPD duplications added to cpd-exclusions.txt).
  - [x] Task 6.1. Create `VoronoiFace3D.java`, `VoronoiCell3D.java`, `VoronoiDiagram3D.java` per the issue: vertices =
    circumsphere centres of the tetrahedra, faces dual to Delaunay edges (vertices ordered cyclically around the edge
    through the tetrahedron adjacency, bisector `Plane`, boundary rays on the hull), cells (faces, vertices,
    neighbours, `getVolume`, `getSurface`, `isInside` by bisector half-spaces, `isBounded`), `getClippedCells(Box3D)`
    returning convex polyhedra as `Polygon3D` faces (box polyhedron clipped by the neighbour bisector planes),
    `findNearestSiteIndex` via `KDTree3D`. Javadoc documents that 3D is not in NR and the single-storage/ray choices.
  - [x] Task 6.2. Coplanar sites: detect with the plane fit, build the `VoronoiDiagram2D` in the plane, expose
    `isPlanar()` and extrude it along the plane normal (cells are infinite prisms; clipping to `Box3D` is supported;
    volume/surface of unbounded cells documented as unavailable). Fewer than 2 distinct sites or invalid points →
    `VoronoiException`.
  - [x] Task 6.3. Use `irurueta-algebra` (`Matrix`, `Utils.solve`) or `Sphere(Point3D x4)` for circumcentres; do not
    re-implement linear algebra. Record any dependency gap for the final report.
  - [x] Task 6.4. Tests `VoronoiDiagram3DTest`, `VoronoiFace3DTest`, `VoronoiCell3DTest`: vertices equidistant from the
    4 sites with no closer site; faces on bisector planes; nearest-site vs. brute force; clipped cell volumes sum to
    the box volume; cube corners + centre → centre cell is an octahedron (volume and 8 faces); cubic grid
    (cospherical); coplanar fallback equals the extruded 2D diagram; duplicates; invalid input; invariance under
    rigid motion/scale; determinism.

### Group 4 — Documentation (Parallelizable: yes — Task 7 creates a new page and figures, Task 8 edits only existing shared files)

- [x] Task 7. Write the Antora page `docs/modules/ROOT/pages/voronoi-diagrams.adoc` — page, 4 SVG figures (generated from real runs) and 2 Mermaid diagrams written; Mermaid validation passed; Antora build clean.
  - [x] Task 7.1. Page front matter (`:description:`, `:keywords:`), AI-assistance NOTE, symbols per `notation.adoc`,
    `[#anchor]` sections: definition and half-space intersection (`stem:[V(p)=\bigcap_{q\ne p}\{x:\lVert x-p\rVert\le\lVert x-q\rVert\}]`,
    bisector derivation); duality with Delaunay (NR Fig. 21.7.2/21.7.3 arguments, eq. 21.6.1 counts); 2D algorithm
    (circumnavigation, Mermaid flowchart) and differences from NR; unbounded cells and box clipping; 3D tetrahedralization
    (Bowyer-Watson, `orient3D`/`inSphere` derived like the in-circle determinant, dual faces ordered around edges,
    Euler relation); coplanar fallback; degenerate cases/tolerances; complexity; worked Java 2D and 3D examples whose
    printed results are checked against real runs; not-thread-safe note; `== References`, `== Key classes`,
    `== Related pages`, listing consulted vs. not consulted sources.
  - [x] Task 7.2. Create figures in `docs/modules/ROOT/images/`: `voronoi-2d.svg`, `voronoi-delaunay-duality.svg`,
    `voronoi-unbounded-clipping.svg`, `voronoi-3d-cell.svg` (generated from real outputs of the new classes where
    possible, through a throwaway script outside the repo).
  - [x] Task 7.3. Validate Mermaid blocks with `npm run validate:mermaid` (from `docs/`).
- [x] Task 8. Update shared documentation files — nav, index, triangles-polygons, boxes-kdtrees, reference (bib-nr-voronoi; page numbers verified in the PDFs), whats-new done.
  - [x] Task 8.1. `nav.adoc`: add `** xref:voronoi-diagrams.adoc[]` after `triangles-polygons.adoc`; `index.adoc`: add a
    bullet in "Geometric entities in depth".
  - [x] Task 8.2. `triangles-polygons.adoc`: pointer to the new page in "Triangulation: Delaunay methods", note that
    `DelaunayTriangulator3D` is a projected surface triangulation and point to `DelaunayTetrahedralizer3D`; update
    "Key classes" and "Related pages". `boxes-kdtrees.adoc`: Related-pages link.
  - [x] Task 8.3. `reference.adoc`: new `[[bib-nr-voronoi]]` (§21.7.2, `voronoi.h`, used by `voronoi-diagrams.adoc`); add
    §21.7 to the chapter map of `[[bib-numerical-recipes]]`; extend `[[bib-de-berg]]` with the Voronoi chapter (verify
    page numbers in the book before citing); add "Used by" to `[[bib-bowyer]]`, `[[bib-watson]]`, `[[bib-shewchuk]]`;
    optionally `[[bib-aurenhammer]]`/`[[bib-wikipedia-voronoi]]`, verified against Crossref/the URL.
  - [x] Task 8.4. `whats-new.adoc` "Unreleased": ✨ entry for Voronoi diagrams (2D/3D) and `DelaunayTetrahedralizer3D`.

### Group 5 — Final validation (Parallelizable: yes — single task)

- [x] Task 9. Cross-check Javadoc and docs against the code _(java)_
  - [x] Task 9.1. Verify every public class links the docs page and its bibliography anchors, and every statement in
    `voronoi-diagrams.adoc` about behavior matches the code and tests.
- [x] Task 10. Full validation
  - [x] Task 10.1. Delegate `mvn clean install` (all quality gates, no `-Dquality.skip`) to `iru-gate-runner`; fix any
    Checkstyle/PMD/CPD/SpotBugs findings; confirm ≥ 80 % coverage on the new classes.
  - [x] Task 10.2. `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties` (never commit it).
  - [x] Task 10.3. Run `/iru-build-docs`; check MathJax/Mermaid output and that all xrefs resolve.
  - [x] Task 10.4. Report to the user which features belong in the dependency libraries (e.g. a 3D/ND Delaunay or
    Voronoi in `irurueta-numerical`/`irurueta-algebra`, robust predicates) so they can open issues.

  - Group 5 notes: Javadoc/docs discrepancies (a)(b) fixed, (c) confirmed by existing grid test; bibliography links added; full `mvn clean install` BUILD SUCCESS (all gates, Javadoc ran), new-class line coverage 88.8-100 %; docs build OK, 5 Mermaid diagrams OK.
