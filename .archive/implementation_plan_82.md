# Implementation Plan

## Task summary

Add truly 3D surface triangulation methods to the `Triangulator` family (GitHub issue #82, whose body is the detailed
specification), built on the Delaunay tetrahedralization and 3D Voronoi diagram delivered by #79 (already in `develop`):

- `CONVEX_HULL_TRIANGULATOR` → new `ConvexHullTriangulator3D` (boundary faces of the tetrahedralization).
- `ALPHA_SHAPE_TRIANGULATOR` → new `AlphaShapeTriangulator2D` and `AlphaShapeTriangulator3D` (regularised alpha shape).
- `COCONE_TRIANGULATOR` → new `CoconeTriangulator3D` (Voronoi-based surface reconstruction).
- Shared changes (enum, factories), tests, Antora docs, figures, references, what's-new entry.

Source: GitHub issue #82
Base branch: develop

Choices made with the user:
- Default α for an unconfigured `create(ALPHA_SHAPE_TRIANGULATOR)` is **automatic**: a documented factor × the mean
  nearest-neighbour distance computed with `KDTree2D`/`KDTree3D` (deterministic).
- **Cocone is included** in this ticket, as its own final implementation group (Group 4), so it can still be split off if
  it turns out too large.

Choices made on the user's behalf (challenge them in review):
- An empty alpha shape (α too small) throws `TriangulatorException` with a clear message (ticket: "confirm during planning").
- Alpha shapes are the **regularised** variant: only the solid part (kept simplices and their boundary), no dangling
  edges/triangles.
- Coplanar input to the 3D convex hull / alpha / cocone methods falls back to `DelaunayTriangulator3D` (flat hull,
  triangulated once), mirroring #79. `triangulate(Polygon3D)` delegates to `ConstrainedDelaunayTriangulator3D`; in 2D,
  `CONVEX_HULL_TRIANGULATOR` and `COCONE_TRIANGULATOR` map explicitly to `DelaunayTriangulator2D`, and
  `ALPHA_SHAPE_TRIANGULATOR` to `AlphaShapeTriangulator2D`; its polygon overload delegates to `ConstrainedDelaunayTriangulator2D`.
- Shared package-private helpers (`AutomaticAlpha`, boundary-face extraction in `ConvexHullTriangulator3D`) avoid duplication.
- No new dependency. Circumsphere radii come from closed-form determinants / `Sphere(Point3D x4)`; reuse
  `irurueta-algebra` (`Matrix`, `Utils.solve`) for any linear solves. Report to the user at the end any gap found (e.g. a
  per-tetrahedron circumsphere helper, or a 3D Voronoi pole query, that belongs in `irurueta-geometry` itself).
- `DEFAULT_TRIANGULATOR_METHOD` stays `VAN_GOGH_TRIANGULATOR`; existing public API untouched.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`CONVEX_HULL_TRIANGULATOR` and `ALPHA_SHAPE_TRIANGULATOR` added to `TriangulatorMethod`, with `ConvexHullTriangulator3D`, `AlphaShapeTriangulator2D` and `AlphaShapeTriangulator3D` implemented on top of #79's tetrahedralizer and the existing 2D Delaunay." | Task 1, Task 3, Task 4, Task 5 |
| 2 | "`Triangulator2D.create`/`Triangulator3D.create` map every new constant explicitly, with the documented 2D mappings and coplanar/polygon fallbacks." | Task 3, Task 4, Task 5, Task 6, Task 7 |
| 3 | "`COCONE_TRIANGULATOR` implemented on top of `VoronoiDiagram3D`, or split into its own ticket during planning." | Task 1, Task 6, Task 7 |
| 4 | "Tests cover closedness, orientation, Euler characteristic, the α limits and the factories; ≥ 80 % coverage; `mvn clean install` passes all quality gates." | Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 10 |
| 5 | "`triangles-polygons.adoc`, figures, `reference.adoc` and `whats-new.adoc` updated; the site builds cleanly." | Task 8, Task 9, Task 10 |

## Current code state

- `src/main/java/com/irurueta/geometry/TriangulatorMethod.java`: enum `VAN_GOGH_TRIANGULATOR`, `DELAUNAY_TRIANGULATOR`,
  `CONSTRAINED_DELAUNAY_TRIANGULATOR` (Javadoc links the `triangles-polygons.html` page).
- `Triangulator2D.create(method)` / `Triangulator3D.create(method)`: arrow-`switch` with one `case` per constant and a
  Van Gogh `default`. `Polygon2D/3D.setTriangulatorMethod` use them (no change needed).
- Contract: `triangulate(Polygon)`, `triangulate(List<Point>)`, `triangulate(List<Point>, List<int[]> indices)` return
  triangles using the **original** vertex instances (no Steiner points); throw `TriangulatorException`.
- `DelaunayTetrahedralizer3D.tetrahedralize(points, indices)` → record `Tetrahedralization(tetrahedra, neighbours,
  uniqueToOriginal)`: positively oriented tetrahedra with original indices; `neighbours[t][i] == -1` ⇒ face opposite vertex
  `i` is on the hull; duplicates merged; throws `CoplanarPointsException` (coplanar) / `TriangulatorException` (<4 points,
  non-finite).
- `DelaunayTriangulator3D`: planar-projection triangulation (`PlanarProjection.fitPlane`, `ProjectedTriangulation`); the
  polygon overload also projects. `ConstrainedDelaunayTriangulator3D` preserves polygon boundaries.
- `DelaunayTriangulator2D`: repaired 2D Delaunay, counter-clockwise triangles; `Triangle2D` has circumcircle computation.
- `VoronoiDiagram3D` (`getDelaunayTetrahedra()`, `getCells()`, `getFaces()`, `isPlanar()`, `getVertices()`),
  `VoronoiCell3D` (`getVertices()`, `isBounded()`, `getFaces()`, `getNeighbors()`), `VoronoiFace3D` (`getVertices()`,
  `isBounded()`, `getStartRayDirection()`, `getEndRayDirection()`, `getExtrusionDirection()`, `getLeftSite()`,
  `getRightSite()`). `KDTree2D`/`KDTree3D` available for nearest-neighbour queries. `Sphere(Point3D x4)` gives circumspheres.
- Tests: `src/test/java/com/irurueta/geometry/*Test.java` (JUnit 5): `Triangulator2DTest`, `Triangulator3DTest`,
  `TriangulatorMethodTest`, `DelaunayTriangulator*Test`, `DelaunayTetrahedralizer3DTest`, `VoronoiDiagram3DTest`.
- Docs: `docs/modules/ROOT/pages/triangles-polygons.adoc` (sections "Triangulation: Delaunay methods", "How the methods are
  selected", "References", "Key classes"), `voronoi-diagrams.adoc`, `reference.adoc` (`[[bib-…]]` anchors; existing
  `bib-bowyer`, `bib-watson`, `bib-shewchuk`, `bib-nr-delaunay`, `bib-de-berg`), `whats-new.adoc`; figures in
  `docs/modules/ROOT/images/`; MathJax (`stem:[]`) and Mermaid enabled.
- Project type: java-library, Java 21, Maven (no wrapper). Quality gates at `verify` (Checkstyle, PMD, CPD, SpotBugs, JaCoCo).
  Follow CLAUDE.md: no `m` field prefix, members ordered public→private, `final var`, test names
  `methodBeingTested_whenCondition_expectedResult`, no `volatile` (document single-thread use), Javadoc linking the docs
  page and bibliography anchors. Never commit `build-info.properties`.
- Archived precedent: `.archive/implementation_plan_79.md` (tetrahedralizer/Voronoi, docs conventions),
  `implementation_plan_46.md` (docs accuracy rule: cite only verified sources).

## Implementation steps

### Group 1 — Foundations (Parallelizable: yes — disjoint files)

- [x] Task 1. Add the new `TriangulatorMethod` constants _(java)_ — TriangulatorMethod, TriangulatorMethodTest (enum, no executable logic); Triangulator2D/3DTest `create` loop limited to the 3 wired methods until Group 5; no new quality issues.
  - [x] Task 1.1. In `TriangulatorMethod.java` add `CONVEX_HULL_TRIANGULATOR`, `ALPHA_SHAPE_TRIANGULATOR` and
    `COCONE_TRIANGULATOR` after the existing constants, each with Javadoc stating which dimensions it really supports
    (hull: 3D surface, 2D = Delaunay; alpha: 2D and 3D; cocone: 3D, 2D = Delaunay) and the coplanar/polygon fallbacks.
  - [x] Task 1.2. Update `TriangulatorMethodTest` (constants present, `valueOf`/`values` order).
- [x] Task 2. Add the automatic-α helper `AutomaticAlpha` _(java)_ — AutomaticAlpha (FACTOR = 3.0), AutomaticAlphaTest (~96% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create package-private final class `AutomaticAlpha` in `AutomaticAlpha.java` with documented constant
    `FACTOR` and static `forPoints2D(List<Point2D>)` / `forPoints3D(List<Point3D>)`: factor × mean nearest-neighbour
    distance via `KDTree2D`/`KDTree3D` (distinct points only; throws `TriangulatorException` for degenerate input).
  - [x] Task 2.2. Add `AutomaticAlphaTest` (determinism, regular grid value, duplicates ignored, degenerate input throws).

### Group 2 — Convex hull and 2D alpha shape (Parallelizable: yes — Task 3 and Task 4 touch different files)

- [x] Task 3. Implement `ConvexHullTriangulator3D` _(java)_ — implemented, tests added (ConvexHullTriangulator3D.java, ConvexHullTriangulator3DTest.java); validated: ConvexHullTriangulator3D 97% line, 95% branch; mvn clean install passes all gates
  - [x] Task 3.1. Create `ConvexHullTriangulator3D extends Triangulator3D` (`getMethod()` returns
    `CONVEX_HULL_TRIANGULATOR`). List overloads: tetrahedralize with `DelaunayTetrahedralizer3D`, return faces whose
    neighbour is `-1`, oriented counter-clockwise from outside (outward normal), using the original `Point3D` instances;
    `indices` receives original indices. Expose a package-private static `boundaryFaces(Tetrahedralization, Predicate/kept
    set)` reusable by the alpha shape.
  - [x] Task 3.2. `CoplanarPointsException` → fall back to `DelaunayTriangulator3D`; `triangulate(Polygon3D)` → delegate to
    `ConstrainedDelaunayTriangulator3D`. Document both, plus "not thread-safe" and docs/bibliography links.
  - [x] Task 3.3. `ConvexHullTriangulator3DTest`: random clouds (every point on/inside every face plane), closed surface
    (each edge in exactly 2 faces), Euler V−E+F=2, outward orientation (positive divergence-theorem volume), volume equals
    the sum of tetrahedra volumes, cube, sphere samples, duplicates, coplanar fallback, <4 points, polygon delegation,
    `indices` output.
- [x] Task 4. Implement `AlphaShapeTriangulator2D` _(java)_ — implemented AlphaShapeTriangulator2D and AlphaShapeTriangulator2DTest; validated: AlphaShapeTriangulator2D 97% line, 94% branch; mvn clean install passes all gates.
  - [x] Task 4.1. Create `AlphaShapeTriangulator2D extends Triangulator2D` with `getAlpha()`/`setAlpha(double)` (> 0, else
    `IllegalArgumentException`), default automatic (`AutomaticAlpha.forPoints2D`, computed per call when unset). Keep
    `DelaunayTriangulator2D` triangles with circumradius ≤ α; empty result → `TriangulatorException` with a clear
    message. Polygon overload delegates to `ConstrainedDelaunayTriangulator2D`.
  - [x] Task 4.2. `AlphaShapeTriangulator2DTest`: α=∞ equals `DelaunayTriangulator2D`; α below the minimum circumradius
    throws; L-shaped cloud recovers the concavity (area < hull area); automatic α deterministic; setters/validation;
    indices; polygon delegation.

### Group 3 — 3D alpha shape (Parallelizable: yes — single task; depends on Group 2)

- [x] Task 5. Implement `AlphaShapeTriangulator3D` _(java)_ — tests in AlphaShapeTriangulator3DTest (97% line, 86% branch), `mvn clean install` with all quality gates passes.
  - [x] Task 5.1. Create `AlphaShapeTriangulator3D extends Triangulator3D` with `getAlpha()`/`setAlpha(double)` and automatic
    default (`AutomaticAlpha.forPoints3D`). Keep tetrahedra with circumsphere radius ≤ α and return the boundary triangles
    (faces of exactly one kept tetrahedron, neighbour absent or not kept), oriented outward, via
    `ConvexHullTriangulator3D.boundaryFaces`. Regularised: solid part only. Empty → `TriangulatorException`. Coplanar
    fallback and polygon delegation as in Task 3.
  - [x] Task 5.2. `AlphaShapeTriangulator3DTest`: α=∞ equals `ConvexHullTriangulator3D`; α below minimum circumradius
    throws; C-shaped / torus-like cloud recovers the concavity; surface closed and outward oriented; automatic α
    deterministic; coplanar/polygon/indices.

### Group 4 — Cocone surface reconstruction (Parallelizable: yes — single task; depends on Group 3 for shared boundary helpers)

- [x] Task 6. Implement `CoconeTriangulator3D` _(java)_ — `CoconeTriangulator3D` + `CoconeTriangulator3DTest` (15 tests; 94% line / 93% branch coverage, `mvn clean install` passes Checkstyle/PMD/CPD/SpotBugs; no new issues). VoronoiDiagram3D gaps: no pole query, no tetrahedron-to-Voronoi-vertex map (vertices are merged), no Delaunay-triangle-to-dual-edge query; circumcentres recomputed with `Sphere`.
  - [x] Task 6.1. Create `CoconeTriangulator3D extends Triangulator3D` on top of `VoronoiDiagram3D`: poles (farthest Voronoi
    vertex of each cell; for unbounded cells the averaged outward normal of the adjacent hull faces), cocone test with
    θ = π/8 on each Delaunay triangle's dual Voronoi edge, candidate triangle pruning, manifold extraction (prune sharp
    edges, walk the outer component), outward orientation, original instances/indices. Coplanar fallback and polygon
    delegation as above. Document any `VoronoiDiagram3D` gaps found (e.g. missing pole query).
  - [x] Task 6.2. `CoconeTriangulator3DTest`: sphere and torus samples give a closed manifold (each edge in 2 faces, each
    vertex link a single cycle), genus via Euler (0 sphere, 1 torus), triangles close to the true surface, outward
    orientation, coplanar/polygon/indices. If the algorithm proves infeasible within budget, stop and report so the user
    can split it into its own ticket.

### Group 5 — Factories (Parallelizable: yes — single task; depends on Groups 2–4)

- [x] Task 7. Wire the factories _(java)_
  - [x] Task 7.1. `Triangulator3D.create`: explicit cases `CONVEX_HULL_TRIANGULATOR → ConvexHullTriangulator3D`,
    `ALPHA_SHAPE_TRIANGULATOR → AlphaShapeTriangulator3D`, `COCONE_TRIANGULATOR → CoconeTriangulator3D`; update Javadoc.
  - [x] Task 7.2. `Triangulator2D.create`: `CONVEX_HULL_TRIANGULATOR` and `COCONE_TRIANGULATOR` → `DelaunayTriangulator2D`
    (documented), `ALPHA_SHAPE_TRIANGULATOR → AlphaShapeTriangulator2D`; update Javadoc.
  - [x] Task 7.3. Extend `Triangulator2DTest`, `Triangulator3DTest` (every constant returns the documented class) and
    `Polygon2DTest`/`Polygon3DTest` (`setTriangulatorMethod` works with the new methods).

### Group 6 — Documentation (Parallelizable: yes — Task 8 only creates images, Task 9 only edits the .adoc files)

- [x] Task 8. Generate figures from real outputs
  - [x] Task 8.1. Write a throwaway generator (scratchpad, not committed) that runs the new triangulators and emits
    `docs/modules/ROOT/images/convex-hull-3d.svg`, `alpha-shape-2d.svg` (same cloud, several α) and `cocone.svg`.
- [x] Task 9. Update the Antora docs
  - [x] Task 9.1. `triangles-polygons.adoc`: new section "Truly 3D surface triangulations" (projection limitation, convex
    hull as boundary of the tetrahedralization, alpha shapes with `stem:` α-ball/circumradius filter, regularised variant,
    choosing α, α=∞ limit, Cocone poles/cocone angle/manifold extraction); update the method-selection table, "How the
    methods are selected" (2D mappings and fallbacks), the Polygon-overload warning, "Key classes", references; link
    `voronoi-diagrams.adoc`.
  - [x] Task 9.2. `reference.adoc`: add anchors for Edelsbrunner–Kirkpatrick–Seidel 1983, Edelsbrunner–Mücke 1994,
    Amenta–Bern–Kamvysselis 1998, Amenta–Choi–Dey–Leekha 2002, each **verified against Crossref/DOI before citing**, in the
    existing "Bibliographic details verified…" style; update the anchor index comment.
  - [x] Task 9.3. `whats-new.adoc` "Unreleased": ✨ entry listing the new methods; update Javadoc links/anchors of the new
    classes if needed.

### Group 7 — Final validation (Parallelizable: yes — single task)

- [x] Task 10. Validate everything
  - [x] Task 10.1. Delegate to `iru-gate-runner`: `mvn clean install` (tests, coverage ≥ 80 %, Checkstyle, PMD, CPD,
    SpotBugs) passes; then `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 10.2. Build the Antora site (`/iru-build-docs`); check MathJax/Mermaid output and xrefs.
  - [x] Task 10.3. Report to the user any dependency gaps found (irurueta-algebra / -numerical / this library).
