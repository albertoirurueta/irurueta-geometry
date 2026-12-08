# Implementation Plan

## Task summary

Add a **dimension-independent Delaunay triangulation and Voronoi diagram** (GitHub issue #84), generic over
`Point<P>` like `Box<P>` and `KDTree<P>`, usable for any dimension `d ≥ 2` (practical up to `d ≈ 6`-`8`).
New public classes: `DelaunayTriangulatorND<P>`, `VoronoiDiagramND<P>`, `VoronoiCellND<P>` and
`DegeneratePointsException`, over a package-private `DelaunayEngineND` that mirrors `DelaunayEngine3D`
(Bowyer-Watson, flat `int[]` storage with stride `d + 1`, fixed-seed random insertion, walking point location,
fuzzing fallback) with allocation-free `d`-dimensional `orient`/`inSphere` predicates. The 2D/3D classes stay unchanged
and become test oracles. The N-dimensional point/box/k-d tree prerequisite (#85) is already merged
(`PointND`, `InhomogeneousPointND`, `BoxND`, `KDTreeND`).

Source: GitHub issue #84
Base branch: develop
Blocked by: albertoirurueta/irurueta-algebra#32 (allocation-free in-place determinant/solve on `double[]` workspaces) and
albertoirurueta/irurueta-algebra#33 (robust adaptive-precision sign-of-determinant predicates for any dimension). Resume
this plan once both are released: bump `irurueta-algebra` in `pom.xml` (Task 0) and build the predicates on them.

Choices made with the user:
- **Generic typing `P extends Point<P>`** (as in the issue). Sites are only read through `getDimensions()` and
  `getInhomogeneousCoordinate(int)`; internally they are copied into flat `double[]`. Nearest-site queries use a
  `KDTreeND` built over `InhomogeneousPointND` copies of the distinct sites (brute force below `KDTree.MIN_PTS`),
  so no `P` factory is needed.
- **Degenerate input** (all points in an affine subspace of dimension `< d`) throws a new
  **`DegeneratePointsException extends TriangulatorException`**; no projection fallback (out of scope here).
- **Voronoi `clip(Box<P>)` and `getVolume()` are implemented now** (not deferred).
- **Predicates are allocation-free** on a reusable `double[]` workspace. Originally planned as a hand-written Gaussian
  elimination; the user then chose to implement the missing pieces in `irurueta-algebra` first, so the predicates use
  the in-place determinant of albertoirurueta/irurueta-algebra#32 and the exact sign-of-determinant of
  albertoirurueta/irurueta-algebra#33 (which can also replace the fuzzing fallback for robustness; keep fuzzing only
  as a last resort if #33's API does not cover a case).

Choices made on the user's behalf (challenge them in review):
- Public result type is a record `DelaunayTriangulatorND.Triangulation(List<int[]> simplices, List<int[]> neighbours,
  List<Integer> uniqueToOriginal)` with simplices in original point indices, positively oriented, neighbour `i` across
  the facet opposite vertex `i` (`-1` on the hull); duplicates merged to the first occurrence, as in
  `DelaunayTetrahedralizer3D.Tetrahedralization`.
- Class names follow the issue; `VoronoiException` (existing) reports non-finite circumcentres / invalid input.
- **Hull repair**: after dropping zero-volume simplices, only the facets adjacent to removed simplices are examined and
  re-wrapped (generalised gift wrapping on `(d-1)`-facets), avoiding the quadratic cost of the 3D version.
- **Voronoi cells** hold the site, the Delaunay neighbour sites (the cell is the intersection of their bisector
  half-spaces), vertex indices and `isBounded()` (false for hull sites). No ordered face lattice is exposed.
- **Clipped cell** (`clip(Box<P>)`) is returned as a record `ClippedCell(List<double[]> halfSpaces, List<double[]>
  vertices)`: H-representation (`a·x ≤ b`, stored as `d + 1` doubles) plus V-representation obtained by enumerating
  the `d`-subsets of tight constraints (neighbour bisectors + `2d` box faces), keeping feasible solutions and merging
  duplicates. Cost is combinatorial in the number of neighbours; documented as intended for small `d`.
- **Volume** (`getVolume()` and `ClippedCell.getVolume()`): the convex hull of a vertex set is filled by its own
  Delaunay triangulation, so the volume is the sum of the simplex volumes (`|det|/d!`) of
  `DelaunayTriangulatorND` applied to the cell vertices (instead of a facet fan, which would need the face lattice).
  Unbounded cells report `Double.POSITIVE_INFINITY`.
- Dependencies: `irurueta-algebra` `Utils.solve` (`d × d` circumcentre systems) and `Matrix` are reused for the
  non-hot-path solves. The features that were missing in `irurueta-algebra` are filed as
  albertoirurueta/irurueta-algebra#32 and albertoirurueta/irurueta-algebra#33 (this plan is blocked on them).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`DelaunayTriangulatorND` produces a valid Delaunay triangulation for any `d ≥ 2`, matching #79's 2D/3D results." | Task 2, Task 3 |
| 2 | "`VoronoiDiagramND` provides vertices, cells, `isInside`, nearest-site queries and boundedness for any `d ≥ 2`. Clipping and volume are implemented or explicitly deferred to a follow-up issue during planning." | Task 4, Task 5 |
| 3 | "The decision on an N-dimensional `Point` (and `BoxND`/`KDTreeND`) is made and implemented or deferred with a referenced issue." | derived: already implemented by #85 (`InhomogeneousPointND`, `BoxND`, `KDTreeND`); reused by Task 4, documented in Task 7 |
| 4 | "Predicates allocate nothing per call; any hand-written linear algebra is justified per CLAUDE.md, and missing `irurueta-algebra` features are reported." | Task 0, Task 2.1, Task 8.3 (features reported as irurueta-algebra#32 and #33) |
| 5 | "Tests listed above pass; ≥ 80 % coverage; `mvn clean install` passes all quality gates; docs updated and the site builds cleanly." | Tasks 2.3, 3.3, 4.4, 5.3, Tasks 6-8 |
| 6 | derived: degenerate input, fewer than `d + 1` points and non-finite points are rejected with documented exceptions; duplicates merged; results deterministic | Task 1, Task 3 |
| 7 | derived: measured performance versus the 2D/3D classes is reported | Task 8.2 |

## Current code state

- `src/main/java/com/irurueta/geometry/DelaunayEngine3D.java` (841 lines, package-private, `final`): Bowyer-Watson.
  Constants `FUZZ = 1e-6`, `BIG_SCALE = 1000`, `FUZZ_ATTEMPTS = 5`, `SEED = 14921620L`, `INITIAL_CAPACITY = 64`,
  `N = 4`. State: `xs/ys/zs` (points + `N` super vertices), flat `int[] vertices`/`neighbours` (stride `N`), `status`,
  `marks`/`stamp`, `cavity`, `boundaryVertices/Outside/OutsideFace/Face`, `pendingEdges` (`Map<Long,Integer>`),
  `SplittableRandom`. Methods: constructor (bbox, super-tetrahedron, shuffled insertion), `getTreeSize`, `isAlive`,
  `isResultTetrahedron` (no super vertex), `getVertex(t,i)`, `getNeighbor(t,face)`, static `orient3D`/`inSphere`,
  private `locate` (walk with random start offset, exhaustive fallback), `insertPoint` (fuzz + retry),
  `tryInsert`, `collectCavity`, `collectBoundary`, `fillCavity`, capacity helpers. `suppressions.xml` suppresses
  `ParameterNumber` for it; `cpd-exclusions.txt` lists the `DelaunayEngine`/`DelaunayEngine3D` mirror pair.
- `DelaunayTetrahedralizer3D.java` (530 lines): `MIN_POINTS = 4`, `RELATIVE_TOLERANCE = 1e-12`; `tetrahedralize(points[,
  indices])` validates (`readCoordinates`), merges duplicates through a `Coordinates` record, rejects coplanar sets
  (`areCoplanar`), runs the engine, drops zero-volume tetrahedra, `repairHull` (gift wrapping with `FaceKey`/
  `toggleFaces`), `buildNeighbours`; returns record `Tetrahedralization(tetrahedra, neighbours, uniqueToOriginal)`.
- `VoronoiDiagram3D.java` / `VoronoiCell3D.java` (public final): API `getSites`, `getNumSites`, `getNumDistinctSites`,
  `getVertices`, `getCells`, `getCell`, `getDelaunayTetrahedra`, `findNearestSiteIndex` (uses `KDTree3D`, brute force
  fallback), cell `getSiteIndex`, `getSite`, `isBounded`, `getVertexIndices`, `getNeighbors`, `isInside(p[, threshold])`,
  `clip(Box3D)`. Exceptions: `VoronoiException`, `TriangulatorException`, `CoplanarPointsException`.
- #85 classes: `PointND` (abstract), `InhomogeneousPointND(double...)`, `BoxND` (`contains`, `getVolume`),
  `KDTreeND(Collection<? extends PointND>)` (≥ 3 points, one dimension), `KDTree.nearestIndex(P)`; `Box<P>` exposes
  `getLo()/getHi()`; `Point<P>` has `getDimensions()`, `getInhomogeneousCoordinate(int)`.
- `irurueta-algebra` 1.5.0: `Matrix`, `Utils.solve`, `LUDecomposer.determinant()/isSingular()`,
  `SingularValueDecomposer` (sources unpacked in the scratchpad). No `double[]`-workspace determinant.
- Tests: `src/test/java/com/irurueta/geometry/*Test.java` (JUnit 5), names `methodBeingTested_whenCondition_expectedResult`.
- Docs (`docs/modules/ROOT/pages`): `voronoi-diagrams.adoc` (sections up to "Complexity", "Worked examples",
  "References", "Key classes", "Related pages"), `boxes-kdtrees.adoc`, `reference.adoc` (`[[bib-…]]` anchors:
  `bib-bowyer`, `bib-watson`, `bib-shewchuk`, `bib-de-berg`), `whats-new.adoc` ("Unreleased"), `nav.adoc`.
- Precedents: `.archive/implementation_plan_79.md` (engine + wrapper + Voronoi + docs groups), `_85.md` (N-D conventions),
  `_82.md`, `_46.md` (docs conventions, cite only consulted sources).
- Project type: java-library, Maven (no wrapper), Java 21, quality gates at `verify` (Checkstyle, PMD, CPD, SpotBugs, JaCoCo).

## Implementation steps

Conventions for every code task (CLAUDE.md): no Hungarian notation; members ordered public → private; `final var`
for locals; no `volatile`; class Javadoc states "not thread-safe" and links the docs page
(`https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html`); Javadoc on every
public/protected member; public API of existing classes preserved; license header on new files; tests named
`methodBeingTested_whenCondition_expectedResult`, test methods package-private, helpers private. Run the touched tests by
delegating to `iru-gate-runner` (`iru-java-test` with the class selector), never inline.

### Group 0 — Dependency update (Parallelizable: yes — single task)

- [ ] Task 0. Bump `irurueta-algebra` _(java)_
  - [ ] Task 0.1. Check that albertoirurueta/irurueta-algebra#32 and #33 are closed and released; set the released
    version in `pom.xml` (`<artifactId>irurueta-algebra</artifactId>`), unzip its `-sources.jar` from
    `~/.m2/repository/com/irurueta/irurueta-algebra/<version>/` into the scratchpad and note the exact new API names
    (in-place determinant/solve, exact sign predicate) in this plan before Group 1 starts.
  - [ ] Task 0.2. Run the full unit test suite via `iru-gate-runner` to confirm the bump breaks nothing.

### Group 1 — Foundations (Parallelizable: yes — Task 1 and Task 2 touch disjoint files)

- [ ] Task 1. Add `DegeneratePointsException` _(java)_
  - [ ] Task 1.1. Create `DegeneratePointsException extends TriangulatorException` (no-arg, message, cause, message+cause
    constructors, `serialVersionUID`) in `DegeneratePointsException.java`; Javadoc: thrown when the points lie in an
    affine subspace of dimension lower than the space they are triangulated in.
  - [ ] Task 1.2. Add `DegeneratePointsExceptionTest` covering every constructor (message/cause propagation, `instanceof
    TriangulatorException`).
- [ ] Task 2. Add `DelaunayEngineND` (package-private) with `d`-dimensional predicates _(java)_
  - [ ] Task 2.1. Create `DelaunayEngineND.java` mirroring `DelaunayEngine3D`: constructor
    `DelaunayEngineND(double[] coordinates, int npts, int dimensions) throws TriangulatorException` where coordinates is
    row-major (`npts × d`), copied into a buffer with `d + 1` extra super-simplex vertices (regular simplex of radius
    `BIG_SCALE * size` around the bbox centre, positively oriented). Stride `d + 1`; flat `int[] vertices`/`neighbours`,
    `status`, `marks`; fixed-seed shuffled insertion; `locate` walk (random start facet, exhaustive fallback);
    `insertPoint` with fuzzing (`FUZZ`, `FUZZ_ATTEMPTS`) and retry; `collectCavity` (BFS on in-sphere); star-shaped check
    of the cavity boundary (every boundary facet must see the new point with positive orientation); `fillCavity` creating
    one simplex per boundary facet and stitching neighbours by matching the sorted `d` vertex indices of each shared
    facet (`Map<FacetKey,…>` or sorted `long`-packed key for small `d`). Accessors `getTreeSize`, `isAlive`,
    `isResultSimplex` (no super vertex), `getVertex(s,i)`, `getNeighbor(s,i)`, `getDimensions`.
    Predicates (static, allocation-free, take a reusable `double[] workspace` of `(d + 2)²`):
    - `orient(coordinates, vertexIndices…, d, workspace)`: sign of the `d × d` determinant of `[p_i - p_d]`, filled
      into the workspace and evaluated with the exact sign-of-determinant of irurueta-algebra#33 (fast filtered path,
      exact fallback), or the in-place determinant of irurueta-algebra#32 where only a magnitude is needed;
    - `inSphere(…)`: the `(d+1) × (d+1)` determinant of `[p_i - q, |p_i - q|²]` (translated to the query point `q`, so
      it reduces the `(d+2)×(d+2)` lifted determinant), sign-corrected by the simplex orientation.
    Javadoc derives both determinants and the sign convention and links the irurueta-algebra API used. Do **not**
    hand-write an elimination. Add `ParameterNumber` suppression if Checkstyle requires it in `suppressions.xml`.
  - [ ] Task 2.2. Add the `DelaunayEngine`/`DelaunayEngineND` (and `DelaunayEngine3D`/`DelaunayEngineND`) mirror pairs to
    `cpd-exclusions.txt` only if CPD reports them.
  - [ ] Task 2.3. Add `DelaunayEngineNDTest`: `orient`/`inSphere` signs on hand-made cases in 2D, 3D, 4D (unit simplex,
    cospherical points = 0, permutation sign flips); agreement with `DelaunayEngine.inCircle`-style 2D and
    `DelaunayEngine3D.orient3D`/`inSphere` on random inputs; empty-circumsphere property and mutual neighbours for random
    points in 2D-5D; determinism (same seed, same simplices); fuzzed degenerate inputs (cospherical grid, duplicates);
    a test asserting the predicates leave their workspace-free inputs untouched. Run via `iru-gate-runner`.

### Group 2 — Public triangulator (Parallelizable: yes — single task)

- [ ] Task 3. Add `DelaunayTriangulatorND<P extends Point<P>>` _(java)_
  - [ ] Task 3.1. Create `DelaunayTriangulatorND.java`: `triangulate(List<P> points)` and `triangulate(List<P> points,
    List<int[]> indices)` (same pattern as `DelaunayTetrahedralizer3D`), `static int minPoints(int dimensions)` /
    `MIN_DIMENSIONS = 2`. Validation: non-null/non-empty, one common dimension `≥ 2`, at least `d + 1` points, finite
    coordinates (`TriangulatorException` otherwise). Merge exact duplicates (first occurrence) with a coordinate-array key
    record; reject affine-degenerate sets with `DegeneratePointsException` (detect via the engine's first simplex or a
    rank test with `RELATIVE_TOLERANCE = 1e-12` relative to the bounding size). Run `DelaunayEngineND`, collect result
    simplices, drop zero-volume ones (volume `< RELATIVE_TOLERANCE · size^d`), orient positively.
  - [ ] Task 3.2. Hull repair generalised to dimension `d`: compute facet incidence of the kept simplices, and for the
    facets adjacent to removed simplices only, gift-wrap new simplices over hull facets whose outward half-space still
    contains points; stop with `TriangulatorException` after `MAX_REPAIR_STEPS_PER_POINT` steps. Build `neighbours` by
    matching sorted facets. Return the `Triangulation` record (defensive `List.copyOf`).
  - [ ] Task 3.3. Add `DelaunayTriangulatorNDTest` (uses a test-only `Point` implementation and `InhomogeneousPointND`):
    - 2D/3D agreement with `DelaunayTriangulator2D`/`DelaunayTetrahedralizer3D` on random sets, including duplicates
      (same simplex sets up to vertex order);
    - in 4D and 5D on random points: empty-circumsphere property (tolerance); simplex volumes add up to the convex-hull
      volume (hull volume computed via the same union check on a brute-force hull or a known polytope such as a hypercube
      grid); every facet shared by exactly 2 simplices or on the hull; Euler characteristic `Σ_k (-1)^k f_k = 1`
      counting faces of every dimension;
    - degenerate input (points in a hyperplane → `DegeneratePointsException`), fewer than `d + 1` points, mixed
      dimensions, NaN/infinite coordinates, null/empty, `d = 1` rejected;
    - determinism for the fixed seed; cube/hypercube grids (cospherical).
    Run via `iru-gate-runner`.

### Group 3 — Voronoi diagram core (Parallelizable: yes — single task)

- [ ] Task 4. Add `VoronoiCellND<P>` and `VoronoiDiagramND<P>` (core queries) _(java)_
  - [ ] Task 4.1. Create `VoronoiDiagramND.java` (`public final class VoronoiDiagramND<P extends Point<P>>`):
    constructor `VoronoiDiagramND(List<P> sites) throws VoronoiException` wrapping `TriangulatorException`/
    `DegeneratePointsException` into `VoronoiException` (cause kept). Vertices: circumcentre of every Delaunay simplex,
    solving the `d × d` system `2 (p_i - p_0)·c = |p_i|² - |p_0|²` with `Matrix`/`Utils.solve`, merged with the same
    bounding-size-relative tolerance as #79 (`RELATIVE_TOLERANCE`), `VoronoiException` for non-finite centres.
    Accessors `getSites`, `getNumSites`, `getNumDistinctSites`, `getVertices` (as `double[]` coordinate arrays),
    `getCells`, `getCell(int)`, `getDelaunaySimplices`, `getDimensions`, `findNearestSiteIndex(P)` / `findNearestSite(P)`
    (through a `KDTreeND` over `InhomogeneousPointND` copies of the distinct sites; brute force when fewer than
    `KDTree.MIN_PTS`; dimension mismatch → `IllegalArgumentException`).
  - [ ] Task 4.2. Create `VoronoiCellND.java` (`public final class VoronoiCellND<P extends Point<P>>`): `getSiteIndex`,
    `getSite`, `isBounded` (false for hull sites, i.e. sites in a hull facet), `getVertexIndices`, `getVertices`,
    `getNeighbors` (Delaunay neighbour sites), `isInside(P)` / `isInside(P, threshold)` through the bisector half-spaces
    of the neighbours. Duplicate sites map to the first occurrence's cell.
  - [ ] Task 4.3. Javadoc for both classes: `d`-dimensional definition, differences from the 2D/3D classes (no ordered
    face/edge structures), the limits (`O(n^⌈d/2⌉)` simplices, floating-point predicate robustness degrades with `d`,
    recommend `KDTree` above `d ≈ 6`-`8`).
  - [ ] Task 4.4. Add `VoronoiDiagramNDTest` and `VoronoiCellNDTest`: 2D/3D agreement with `VoronoiDiagram2D`/`3D`
    (same vertex sets up to tolerance, same neighbour sets, same boundedness); in 4D/5D each vertex is equidistant to its
    `d + 1` simplex sites and no site is closer; partition property (random queries inside only the cell of the brute-force
    nearest site); hull sites unbounded and interior sites bounded; nearest site vs. brute force; duplicates; invalid input
    (null, `< d + 1` distinct sites, mixed dimensions, non-finite, degenerate hyperplane → `VoronoiException`);
    determinism. Run via `iru-gate-runner`.

### Group 4 — Clipping and volume (Parallelizable: no — Task 5 extends the classes Task 4 introduces)

- [ ] Task 5. Add `clip(Box<P>)` and `getVolume()` to the N-D cells _(java)_
  - [ ] Task 5.1. In `VoronoiCellND` add `ClippedCell clip(Box<P> box)` and the nested public record
    `ClippedCell(List<double[]> halfSpaces, List<double[]> vertices)` with `getVolume()` and `isEmpty()`: build the
    constraint set (neighbour bisectors + `2d` box faces), enumerate `d`-subsets of constraints with `Utils.solve`/an
    elimination, keep feasible solutions (tolerance relative to the box size), merge duplicates; empty when fewer than
    `d + 1` affinely independent vertices. Guard the combinatorial cost (document; throw `IllegalArgumentException` above a
    documented subset limit, or iterate lazily). Add `VoronoiDiagramND.getClippedCells(Box<P>)`.
  - [ ] Task 5.2. `VoronoiCellND.getVolume()` for bounded cells and `ClippedCell.getVolume()`: triangulate the vertex set
    with `DelaunayTriangulatorND` and sum `|det|/d!` per simplex (documented choice); `+∞` for unbounded cells.
  - [ ] Task 5.3. Extend the tests: clipped cells tile the box (volumes add up to the box volume, a sample point lies in
    exactly the clipped cell of its nearest site), clipped vertices satisfy every half-space, 2D/3D agreement with
    `VoronoiCell2D.clip`/`VoronoiCell3D.clip` areas/volumes, bounded-cell volumes in 2D/3D match `getArea`/`getVolume`,
    unbounded cell volume is infinite, unit-cube sites give known volumes in 4D. Run via `iru-gate-runner`.

### Group 5 — Documentation (Parallelizable: yes — each task edits a different file)

- [ ] Task 6. Document the N-D algorithms in `docs/modules/ROOT/pages/voronoi-diagrams.adoc`
  - [ ] Task 6.1. Add the section "Any number of dimensions": `d`-dimensional `orient` and `inSphere` predicates as
    `stem:` determinants, Bowyer-Watson in `d` dimensions (cavity, star-shapedness, facet stitching), duality (Voronoi
    `k`-faces ↔ Delaunay `(d-k)`-faces), clipping by constraint enumeration and the volume by triangulating the vertex
    set, the complexity bound and when to prefer the 2D/3D classes or a `KDTree`, limits (robustness, performance),
    a worked Java example with `InhomogeneousPointND`; update description/keywords, "Key classes", "Related pages",
    "References" cross-references. Follow the accuracy rule: describe only what the code does (verify against the final
    classes). Validate Mermaid with `npm run validate:mermaid` if diagrams are used.
- [ ] Task 7. Update `docs/modules/ROOT/pages/boxes-kdtrees.adoc`: document that `Box<P>`/`KDTree<P>`/`BoxND`/`KDTreeND`
  are the dimension-independent building blocks reused by `VoronoiDiagramND` for nearest-site queries and clipping.
- [ ] Task 8. Reference, release notes and final gates
  - [ ] Task 8.1. `docs/modules/ROOT/pages/reference.adoc` and `whats-new.adoc`: cite the `d`-dimensional complexity bound
    and predicates (`<<bib-shewchuk>>`, `<<bib-de-berg>>`; add P. McMullen, "The maximum numbers of faces of a convex
    polytope", Mathematika 17 (1970) **only after verifying its DOI** with Crossref); add a ✨ entry in "Unreleased".
  - [ ] Task 8.2. Measure the N-D classes against `DelaunayTriangulator2D`/`DelaunayTetrahedralizer3D` (and the Voronoi
    classes) on random 2D/3D inputs (e.g. a throw-away JMH-less timing test in the scratchpad, not committed) and record
    the slowdown factor in the docs "Complexity" section and in the final report.
  - [ ] Task 8.3. Final gates: delegate `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, JaCoCo ≥ 80 %) to
    `iru-gate-runner`, update `suppressions.xml`/`cpd-exclusions.txt` only when justified, restore
    `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`), build the
    Antora site with `/iru-build-docs`, and run `/iru-update-docs`. Report to the user any further `irurueta-algebra`
    gap found during implementation (irurueta-algebra#32 and #33 already cover the known ones).
