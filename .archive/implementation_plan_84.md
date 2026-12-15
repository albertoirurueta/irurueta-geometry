# Implementation Plan

## Task summary

Add a **dimension-independent Delaunay triangulation and Voronoi diagram** (GitHub issue #84), generic over
`Point<P>` like `Box<P>` and `KDTree<P>`, usable for any dimension `d ≥ 2` (practical up to `d ≈ 6`-`8`).
New public classes: `DelaunayTriangulatorND<P>`, `VoronoiDiagramND<P>`, `VoronoiCellND<P>` and
`DegeneratePointsException`, over a package-private `DelaunayEngineND` that mirrors `DelaunayEngine3D`
(Bowyer-Watson, flat `int[]` storage with stride `d + 1`, fixed-seed random insertion, walking point location,
fuzzing as a last-resort fallback) with allocation-free, exact `d`-dimensional `orient`/`inSphere` predicates from
`irurueta-algebra`'s `RobustPredicates`. Supported dimensions: `2 ≤ d ≤ 8` (the exact in-sphere predicate's limit). The 2D/3D classes stay unchanged
and become test oracles. The N-dimensional point/box/k-d tree prerequisite (#85) is already merged
(`PointND`, `InhomogeneousPointND`, `BoxND`, `KDTreeND`).

Source: GitHub issue #84
Base branch: develop
Evidence: none
Unblocked: albertoirurueta/irurueta-algebra#32 (`InPlaceLU`) and albertoirurueta/irurueta-algebra#33
(`RobustPredicates`) are closed and released in `irurueta-algebra` 1.7.0, which `pom.xml` already declares (#95), so
Task 0 is done. Plan updated on 2026-12-14 against the real 1.7.0 API.

Choices made with the user:
- **Generic typing `P extends Point<P>`** (as in the issue). Sites are only read through `getDimensions()` and
  `getInhomogeneousCoordinate(int)`; internally they are copied into flat `double[]`. Nearest-site queries use a
  `KDTreeND` built over `InhomogeneousPointND` copies of the distinct sites (brute force below `KDTree.MIN_PTS`),
  so no `P` factory is needed.
- **Degenerate input** (all points in an affine subspace of dimension `< d`) throws a new
  **`DegeneratePointsException extends TriangulatorException`**; no projection fallback (out of scope here).
- **Voronoi `clip(Box<P>)` and `getVolume()` are implemented now** (not deferred).
- **Dimension cap `d ≤ 8`** (decided 2026-12-14): `RobustPredicates.MAX_SIZE = 10`, so `inSphereSign` accepts
  `d ≤ 8` and `orientSign` `d ≤ 9`. `DelaunayTriangulatorND` and `VoronoiDiagramND` expose `MIN_DIMENSIONS = 2` and
  `MAX_DIMENSIONS = 8` and reject other dimensions with `IllegalArgumentException`, without a non-exact fallback.
  The cap matches the practical limit of the ticket (`d ≈ 6`-`8`); it is documented and reported as a possible
  `irurueta-algebra` enhancement (larger `MAX_SIZE`).
- **Predicates are exact and allocation-free.** The engine copies the `d + 1` simplex vertices into one reusable
  flat `double[]` (row-major, `(d + 1) · d` values) and calls `RobustPredicates.orientSign(points, d)` and
  `RobustPredicates.inSphereSign(points, query, d)` directly. Their filtered path allocates nothing (per-thread
  buffers); only the rare exact `BigDecimal` path allocates. No hand-written elimination. `inSphereSign` already
  returns the sign relative to the simplex orientation (positive = inside for positively oriented vertices), so no
  extra orientation correction is needed. With exact predicates the Bowyer-Watson cavity is star-shaped; fuzzing stays
  only as a last resort when a cavity check still fails (e.g. a point exactly on a cavity boundary facet).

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
- Dependencies: `irurueta-algebra` `InPlaceLU.solveInPlace(a, n, pivot, b)` (column-major, reusable buffers) solves the
  `d × d` circumcentre systems and the clip vertex-enumeration systems without per-call allocation, and
  `InPlaceLU.detInPlace(a, n)` gives simplex volumes (`|det|/d!`). `SingularMatrixException` from a solve marks a
  degenerate system (skipped in enumeration, `VoronoiException` for a circumcentre).
- **Coordinate conditioning**: points are translated to their bounding-box centre before triangulation, so the
  `RobustPredicates` filter (entries within `[2^-100, 2^100]`) stays on its fast path; the super-simplex at
  `BIG_SCALE` (1000×) the bounding size stays far below that range for reasonable inputs.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`DelaunayTriangulatorND` produces a valid Delaunay triangulation for any `d ≥ 2`, matching #79's 2D/3D results." | unit tests `DelaunayEngineNDTest`, `DelaunayTriangulatorNDTest` (2D/3D oracle agreement; 4D/5D empty-circumsphere, volume, facet, Euler checks); `d ≤ 8` cap documented | Task 2, Task 3 | text |
| 2 | "`VoronoiDiagramND` provides vertices, cells, `isInside`, nearest-site queries and boundedness for any `d ≥ 2`. Clipping and volume are implemented or explicitly deferred to a follow-up issue during planning." | unit tests `VoronoiDiagramNDTest`, `VoronoiCellNDTest` | Task 4, Task 5 | text |
| 3 | "The decision on an N-dimensional `Point` (and `BoxND`/`KDTreeND`) is made and implemented or deferred with a referenced issue." | derived: already implemented by #85 (`InhomogeneousPointND`, `BoxND`, `KDTreeND`); reused by `VoronoiDiagramND` (nearest site, tests) and documented | Task 4, Task 7 | none |
| 4 | "Predicates allocate nothing per call; any hand-written linear algebra is justified per CLAUDE.md, and missing `irurueta-algebra` features are reported." | code review: predicates delegate to `RobustPredicates`/`InPlaceLU` on reusable buffers; final report lists the `MAX_SIZE` cap as an algebra enhancement | Task 0, Task 2.1, Task 8.3 | text |
| 5 | "Tests listed above pass; ≥ 80 % coverage; `mvn clean install` passes all quality gates; docs updated and the site builds cleanly." | `mvn clean install` via `iru-gate-runner`; `/iru-build-docs` | Tasks 2.3, 3.3, 4.4, 5.3, Tasks 6-8 | text |
| 6 | derived: degenerate input, fewer than `d + 1` points, non-finite points and `d` outside `[2, 8]` are rejected with documented exceptions; duplicates merged; results deterministic | unit tests `DelaunayTriangulatorNDTest`, `VoronoiDiagramNDTest` | Task 1, Task 3, Task 4 | text |
| 7 | derived: measured performance versus the 2D/3D classes is reported | throw-away timing run in the scratchpad, result in docs "Complexity" and final report | Task 8.2 | text |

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
- `irurueta-algebra` 1.7.0 (already in `pom.xml` since #95):
  - `RobustPredicates` (`MIN_SIZE = 2`, `MAX_SIZE = 10`): `orientSign(double[] points, int d)` (`1 ≤ d ≤ 9`, sign of
    `det[p_i - p_d]`), `inSphereSign(double[] points, double[] query, int d)` (`1 ≤ d ≤ 8`, equals `orientSign` when the
    query is strictly inside, its opposite when outside, 0 on the sphere), `detSign(m, n[, work])`,
    `requiredWorkSize(n)`. Points are flat row-major (`points[i * d + j]`), never modified; NaN/infinite input →
    `IllegalArgumentException`. Floating-point filter with permanent-based error bound, exact `BigDecimal` fallback;
    filtered path allocation-free (per-thread buffers).
  - `InPlaceLU` (column-major, `a[i + j * n]`): `decompose(a, n, pivot)`, `detInPlace(a, n[, pivot])`,
    `signOfDeterminant(a, n, relativeTolerance)`, `luSolveInPlace(lu, n, pivot, b)`, `solveInPlace(a, n, pivot, b)`
    (throws `SingularMatrixException`).
  - Also `Matrix`, `Utils.solve`, `LUDecomposer`, `SingularValueDecomposer`.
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

- [x] Task 0. Bump `irurueta-algebra` _(java)_ — done by #95 (merged into `develop`, `irurueta-algebra` 1.7.0).
  - [x] Task 0.1. Check that albertoirurueta/irurueta-algebra#32 and #33 are closed and released; set the released
    version in `pom.xml` and note the exact new API names in this plan — both closed on 2026-12-09, 1.7.0 declared,
    API recorded under "Current code state".
  - [x] Task 0.2. Run the full unit test suite to confirm the bump breaks nothing — done by #95's build.

### Group 1 — Foundations (Parallelizable: yes — Task 1 and Task 2 touch disjoint files)

- [x] Task 1. Add `DegeneratePointsException` _(java)_ — DegeneratePointsException(+Test), 100% line coverage, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create `DegeneratePointsException extends TriangulatorException` (no-arg, message, cause, message+cause
    constructors, `serialVersionUID`) in `DegeneratePointsException.java`; Javadoc: thrown when the points lie in an
    affine subspace of dimension lower than the space they are triangulated in.
  - [x] Task 1.2. Add `DegeneratePointsExceptionTest` covering every constructor (message/cause propagation, `instanceof
    TriangulatorException`).
- [x] Task 2. Add `DelaunayEngineND` (package-private) with `d`-dimensional predicates _(java)_ — DelaunayEngineND(+Test), 92.5% line / 83.8% branch coverage, no new quality issues; Task 2.2: CPD reported no duplication, so no `cpd-exclusions.txt` change; no `suppressions.xml` change needed.
  - [x] Task 2.1. Create `DelaunayEngineND.java` mirroring `DelaunayEngine3D`: constructor
    `DelaunayEngineND(double[] coordinates, int npts, int dimensions) throws TriangulatorException` where coordinates is
    row-major (`npts × d`), copied into a buffer with `d + 1` extra super-simplex vertices (regular simplex of radius
    `BIG_SCALE * size` around the bbox centre, positively oriented). Stride `d + 1`; flat `int[] vertices`/`neighbours`,
    `status`, `marks`; fixed-seed shuffled insertion; `locate` walk (random start facet, exhaustive fallback);
    `insertPoint` with fuzzing (`FUZZ`, `FUZZ_ATTEMPTS`) and retry; `collectCavity` (BFS on in-sphere); star-shaped check
    of the cavity boundary (every boundary facet must see the new point with positive orientation); `fillCavity` creating
    one simplex per boundary facet and stitching neighbours by matching the sorted `d` vertex indices of each shared
    facet (`Map<FacetKey,…>` or sorted `long`-packed key for small `d`). Accessors `getTreeSize`, `isAlive`,
    `isResultSimplex` (no super vertex), `getVertex(s,i)`, `getNeighbor(s,i)`, `getDimensions`.
    Predicates (instance methods over a reusable `double[] simplexBuffer` of `(d + 1) · d` values and a `double[]
    queryBuffer` of `d`, allocated once in the constructor):
    - `orient(int simplex)`: copies the simplex's `d + 1` vertex coordinates into `simplexBuffer` and returns
      `RobustPredicates.orientSign(simplexBuffer, d)`; simplices are kept positively oriented (swap two vertices
      when creating one with negative sign, as the 3D engine does);
    - `inSphere(int simplex, int point)`: returns `RobustPredicates.inSphereSign(simplexBuffer, queryBuffer, d)`
      (`> 0` = strictly inside for a positively oriented simplex; the cavity takes strictly-inside simplices only);
    - orientation of a cavity boundary facet with the new point (star-shaped check / new simplex orientation) reuses
      `orientSign` with the new point substituted for the facet's opposite vertex.
    Dimension range `2 ≤ d ≤ 8` validated in the constructor (`IllegalArgumentException`). Coordinates are translated
    to the bounding-box centre before insertion (Task summary, "Coordinate conditioning"). Javadoc states the
    determinants, the sign convention and links the `RobustPredicates` methods used. Do **not** hand-write an
    elimination. Add `ParameterNumber` suppression in `suppressions.xml` only if Checkstyle requires it.
  - [x] Task 2.2. Add the `DelaunayEngine`/`DelaunayEngineND` (and `DelaunayEngine3D`/`DelaunayEngineND`) mirror pairs to
    `cpd-exclusions.txt` only if CPD reports them.
  - [x] Task 2.3. Add `DelaunayEngineNDTest`: `orient`/`inSphere` signs on hand-made cases in 2D, 3D, 4D (unit simplex,
    cospherical points = 0, permutation sign flips); agreement with `DelaunayEngine.inCircle`-style 2D and
    `DelaunayEngine3D.orient3D`/`inSphere` on random inputs; empty-circumsphere property and mutual neighbours for random
    points in 2D-5D; determinism (same seed, same simplices); fuzzed degenerate inputs (cospherical grid, duplicates);
    a test asserting the predicates leave their workspace-free inputs untouched. Run via `iru-gate-runner`.

### Group 2 — Public triangulator (Parallelizable: yes — single task)

- [x] Task 3. Add `DelaunayTriangulatorND<P extends Point<P>>` _(java)_ — DelaunayTriangulatorND(+Test, 23 tests), 96% line / 93% branch coverage, no new Checkstyle/PMD/CPD/SpotBugs issues (`mvn verify` on the ND test classes passes). Hull repair scans the points only for suspicious boundary facets (facets of discarded simplices, facets where the boundary is not locally convex across a ridge, facets created by the repair and their ridge neighbours); every other facet only gets O(d) local-convexity orientation tests, so the cost is O(f d + s n) instead of O(f n) (changed after review on 2026-12-15, because thin hull simplices lost to the super-simplex are not "removed" simplices, so restricting to facets of removed simplices alone would be incorrect).
  - [x] Task 3.1. Create `DelaunayTriangulatorND.java`: `triangulate(List<P> points)` and `triangulate(List<P> points,
    List<int[]> indices)` (same pattern as `DelaunayTetrahedralizer3D`), `static int minPoints(int dimensions)` /
    `MIN_DIMENSIONS = 2`, `MAX_DIMENSIONS = 8`. Validation: non-null/non-empty, one common dimension in `[2, 8]`
    (`IllegalArgumentException` otherwise, documented with the `RobustPredicates` reason), at least `d + 1` points, finite
    coordinates (`TriangulatorException` otherwise). Merge exact duplicates (first occurrence) with a coordinate-array key
    record; reject affine-degenerate sets with `DegeneratePointsException` (detect via the engine's first simplex or a
    rank test with `RELATIVE_TOLERANCE = 1e-12` relative to the bounding size). Run `DelaunayEngineND`, collect result
    simplices, drop zero-volume ones (volume `< RELATIVE_TOLERANCE · size^d`), orient positively.
  - [x] Task 3.2. Hull repair generalised to dimension `d`: compute facet incidence of the kept simplices, and for the
    facets adjacent to removed simplices only, gift-wrap new simplices over hull facets whose outward half-space still
    contains points; stop with `TriangulatorException` after `MAX_REPAIR_STEPS_PER_POINT` steps. Build `neighbours` by
    matching sorted facets. Return the `Triangulation` record (defensive `List.copyOf`).
  - [x] Task 3.3. Add `DelaunayTriangulatorNDTest` (uses a test-only `Point` implementation and `InhomogeneousPointND`):
    - 2D/3D agreement with `DelaunayTriangulator2D`/`DelaunayTetrahedralizer3D` on random sets, including duplicates
      (same simplex sets up to vertex order);
    - in 4D and 5D on random points: empty-circumsphere property (tolerance); simplex volumes add up to the convex-hull
      volume (hull volume computed via the same union check on a brute-force hull or a known polytope such as a hypercube
      grid); every facet shared by exactly 2 simplices or on the hull; Euler characteristic `Σ_k (-1)^k f_k = 1`
      counting faces of every dimension;
    - degenerate input (points in a hyperplane → `DegeneratePointsException`), fewer than `d + 1` points, mixed
      dimensions, NaN/infinite coordinates, null/empty, `d = 1` and `d = 9` rejected, `d = 8` accepted (small set);
    - determinism for the fixed seed; cube/hypercube grids (cospherical).
    Run via `iru-gate-runner`.

### Group 3 — Voronoi diagram core (Parallelizable: yes — single task)

- [x] Task 4. Add `VoronoiCellND<P>` and `VoronoiDiagramND<P>` (core queries) _(java)_ — VoronoiDiagramND, VoronoiCellND (+VoronoiDiagramNDTest 14 tests, VoronoiCellNDTest 7 tests), 97% line / 95% branch (diagram) and 100% (cell) coverage, no new Checkstyle/PMD/CPD/SpotBugs issues (`mvn verify` on the ND test classes passes). The brute-force nearest-site fallback is omitted: at least `d + 1 >= KDTree.MIN_PTS` distinct sites always exist, so the `KDTreeND` is always built. Cell also exposes `getNeighborSites()`.
  - [x] Task 4.1. Create `VoronoiDiagramND.java` (`public final class VoronoiDiagramND<P extends Point<P>>`):
    constructor `VoronoiDiagramND(List<P> sites) throws VoronoiException` wrapping `TriangulatorException`/
    `DegeneratePointsException` into `VoronoiException` (cause kept). Vertices: circumcentre of every Delaunay simplex,
    solving the `d × d` system `2 (p_i - p_0)·c = |p_i|² - |p_0|²` with `InPlaceLU.solveInPlace` on reusable buffers
    (`SingularMatrixException` → `VoronoiException`), merged with the same
    bounding-size-relative tolerance as #79 (`RELATIVE_TOLERANCE`), `VoronoiException` for non-finite centres.
    Accessors `getSites`, `getNumSites`, `getNumDistinctSites`, `getVertices` (as `double[]` coordinate arrays),
    `getCells`, `getCell(int)`, `getDelaunaySimplices`, `getDimensions`, `findNearestSiteIndex(P)` / `findNearestSite(P)`
    (through a `KDTreeND` over `InhomogeneousPointND` copies of the distinct sites; brute force when fewer than
    `KDTree.MIN_PTS`; dimension mismatch → `IllegalArgumentException`).
  - [x] Task 4.2. Create `VoronoiCellND.java` (`public final class VoronoiCellND<P extends Point<P>>`): `getSiteIndex`,
    `getSite`, `isBounded` (false for hull sites, i.e. sites in a hull facet), `getVertexIndices`, `getVertices`,
    `getNeighbors` (Delaunay neighbour sites), `isInside(P)` / `isInside(P, threshold)` through the bisector half-spaces
    of the neighbours. Duplicate sites map to the first occurrence's cell.
  - [x] Task 4.3. Javadoc for both classes: `d`-dimensional definition, differences from the 2D/3D classes (no ordered
    face/edge structures), the limits (`O(n^⌈d/2⌉)` simplices, floating-point predicate robustness degrades with `d`,
    recommend `KDTree` above `d ≈ 6`-`8`).
  - [x] Task 4.4. Add `VoronoiDiagramNDTest` and `VoronoiCellNDTest`: 2D/3D agreement with `VoronoiDiagram2D`/`3D`
    (same vertex sets up to tolerance, same neighbour sets, same boundedness); in 4D/5D each vertex is equidistant to its
    `d + 1` simplex sites and no site is closer; partition property (random queries inside only the cell of the brute-force
    nearest site); hull sites unbounded and interior sites bounded; nearest site vs. brute force; duplicates; invalid input
    (null, `< d + 1` distinct sites, mixed dimensions, non-finite, degenerate hyperplane → `VoronoiException`;
    `d` outside `[2, 8]` → `IllegalArgumentException`);
    determinism. Run via `iru-gate-runner`.

### Group 4 — Clipping and volume (Parallelizable: no — Task 5 extends the classes Task 4 introduces)

- [x] Task 5. Add `clip(Box<P>)` and `getVolume()` to the N-D cells _(java)_ — VoronoiCellND (clip, ClippedCell, getVolume, MAX_CLIP_SUBSETS = 5,000,000), VoronoiDiagramND.getClippedCells; tests in VoronoiCellNDTest and VoronoiDiagramNDTest; 98.5% line / 94.3% branch (cell), 100% (ClippedCell), 97.1% (diagram); `mvn clean verify` passes all gates (6541 tests), no new issues.
  - [x] Task 5.1. In `VoronoiCellND` add `ClippedCell clip(Box<P> box)` and the nested public record
    `ClippedCell(List<double[]> halfSpaces, List<double[]> vertices)` with `getVolume()` and `isEmpty()`: build the
    constraint set (neighbour bisectors + `2d` box faces), enumerate `d`-subsets of constraints solved with
    `InPlaceLU.solveInPlace` on reusable buffers (skip subsets throwing `SingularMatrixException`), keep feasible solutions (tolerance relative to the box size), merge duplicates; empty when fewer than
    `d + 1` affinely independent vertices. Guard the combinatorial cost (document; throw `IllegalArgumentException` above a
    documented subset limit, or iterate lazily). Add `VoronoiDiagramND.getClippedCells(Box<P>)`.
  - [x] Task 5.2. `VoronoiCellND.getVolume()` for bounded cells and `ClippedCell.getVolume()`: triangulate the vertex set
    with `DelaunayTriangulatorND` and sum `|det|/d!` per simplex, `det` from `InPlaceLU.detInPlace` (documented
    choice); `+∞` for unbounded cells.
  - [x] Task 5.3. Extend the tests: clipped cells tile the box (volumes add up to the box volume, a sample point lies in
    exactly the clipped cell of its nearest site), clipped vertices satisfy every half-space, 2D/3D agreement with
    `VoronoiCell2D.clip`/`VoronoiCell3D.clip` areas/volumes, bounded-cell volumes in 2D/3D match `getArea`/`getVolume`,
    unbounded cell volume is infinite, unit-cube sites give known volumes in 4D. Run via `iru-gate-runner`.

### Group 5 — Documentation (Parallelizable: yes — each task edits a different file)

- [x] Task 6. Document the N-D algorithms in `docs/modules/ROOT/pages/voronoi-diagrams.adoc` — new section "Any number of dimensions" (predicates, Bowyer-Watson, duality, clipping/volume, complexity and limits), 4D worked example (values from running the code), measured slowdowns, updated description/keywords, Key classes, Related pages, References; no Mermaid used; secret scan clean.
  - [x] Task 6.1. Add the section "Any number of dimensions": `d`-dimensional `orient` and `inSphere` predicates as
    `stem:` determinants, Bowyer-Watson in `d` dimensions (cavity, star-shapedness, facet stitching), duality (Voronoi
    `k`-faces ↔ Delaunay `(d-k)`-faces), clipping by constraint enumeration and the volume by triangulating the vertex
    set, the complexity bound and when to prefer the 2D/3D classes or a `KDTree`, limits (robustness, performance),
    the supported range `2 ≤ d ≤ 8` and why (exact `RobustPredicates`), a worked Java example with `InhomogeneousPointND`; update description/keywords, "Key classes", "Related pages",
    "References" cross-references. Follow the accuracy rule: describe only what the code does (verify against the final
    classes). Validate Mermaid with `npm run validate:mermaid` if diagrams are used.
- [x] Task 7. Update `docs/modules/ROOT/pages/boxes-kdtrees.adoc`: document that `Box<P>`/`KDTree<P>`/`BoxND`/`KDTreeND`
  are the dimension-independent building blocks reused by `VoronoiDiagramND` for nearest-site queries and clipping.
- [x] Task 8. Reference, release notes and final gates
  - [x] Task 8.1. `docs/modules/ROOT/pages/reference.adoc` and `whats-new.adoc`: cite the `d`-dimensional complexity bound
    and predicates (`<<bib-shewchuk>>`, `<<bib-de-berg>>`; add P. McMullen, "The maximum numbers of faces of a convex
    polytope", Mathematika 17 (1970) **only after verifying its DOI** with Crossref); add a ✨ entry in "Unreleased".
  - [x] Task 8.2. Measure the N-D classes against `DelaunayTriangulator2D`/`DelaunayTetrahedralizer3D` (and the Voronoi
    classes) on random 2D/3D inputs (e.g. a throw-away JMH-less timing test in the scratchpad, not committed) and record
    the slowdown factor in the docs "Complexity" section and in the final report.
  - [x] Task 8.3. Final gates: delegate `mvn clean install` (Checkstyle, PMD, CPD, SpotBugs, JaCoCo ≥ 80 %) to
    `iru-gate-runner`, update `suppressions.xml`/`cpd-exclusions.txt` only when justified, restore
    `build-info.properties` (`git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`), build the
    Antora site with `/iru-build-docs`, and run `/iru-update-docs`. Report to the user, as `irurueta-algebra`
    enhancements: raising `RobustPredicates.MAX_SIZE` (today it caps the N-D classes at `d ≤ 8`), plus any further gap
    found during implementation (irurueta-algebra#32 and #33 already cover the previously known ones).
