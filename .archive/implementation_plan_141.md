# Implementation plan: indexed triangle mesh with adjacency queries (#141)

## Task summary

The library only has triangle soups: the triangulators return `List<Triangle3D>`, where every triangle owns three
`Point3D` objects. There is no shared-vertex representation, no adjacency and no place for per-vertex attributes.

Goal: add `com.irurueta.geometry.mesh.TriangleMesh3D`, an indexed triangle mesh stored in primitive arrays, with optional
per-vertex attributes, validation, conversion from and to `List<Triangle3D>`, adjacency queries, measurements, and the
`Copyable` and `Serializable` conventions of the library. It is the base of mesh cleaning (#142) and simplification (#143).

Source: GitHub issue #141
Base branch: develop
Evidence: text; target: pr

Choices made with the user:
- **Test names follow Checkstyle** (`method_whenCondition_expectedResult`). The test names of the ticket are mapped in
  the coverage table.
- **Modification goes through setters.** The mesh never hands out its internal arrays: getters return copies and
  setters validate. That is what lets the mesh know when its cached adjacency is stale.
- **Degenerate triangles are accepted and ignored.** They add nothing to the area or to vertex normals, and their own
  normal is the zero vector. Removing them is the job of #142.
- **Colours are `float[]`**, components between 0 and 1 by convention (not validated).
- **`TriangleMesh3D` is `Serializable` and `Copyable<TriangleMesh3D>`.**

Choices made on the user's behalf (challenge them in review):
- **Adjacency is an edge table, not a corner table or half-edge structure** (explained to the user, not yet confirmed).
  Every distinct edge is stored once with the list of all its triangles, so an edge with three or more triangles (AC5)
  is answered completely. A corner table has one "opposite triangle" slot per triangle side and cannot do that.
- **Only index changes invalidate the adjacency.** Adjacency depends on the triangle indices and the number of
  vertices, not on coordinates or attributes, so moving a vertex keeps the cache.
- **The cache is serialized and copied** (not `transient`), following `Copyable` R5 ("exact copy, cached values
  included").
- **Normals are `double[]`; texture coordinates are `float[]`.** Normals are geometry (AC6 needs `1e-12`); texture
  coordinates are rendering data, as in `DataChunk` of irurueta-geometry-io.
- **Two kinds of degenerate triangle.** A triangle that repeats a vertex index is skipped by the adjacency (no edges,
  not listed around its vertices, component `-1`). A zero-area triangle with three different indices takes part in the
  adjacency as any other.
- **Connected components are joined through shared edges**, as Open3D, trimesh and MeshLab do. Two parts that touch
  only at one vertex are two components (and the mesh is not manifold).
- **Manifold** means: no edge has more than two triangles, and the triangles around every vertex form one fan.
  Winding consistency is not checked. **Closed** means: at least one edge and no boundary edge.
- **Merging with a tolerance is greedy:** vertices are visited in input order, and every later point within the
  tolerance of a kept vertex takes its index. The kept coordinates are those of the first point (no averaging).
  Triangles that collapse are kept, so the result always has as many triangles as the input.
- **No `equals`/`hashCode`**, as the other entities. "Equal" in R7 and AC7 is checked on the arrays.
- **Absent attributes:** whole-array getters return `null`; `areXxxAvailable()` tells whether they exist.
- **The bounding box covers every vertex**, used by a triangle or not.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R6). A unit cube built from 8 vertices and 12 triangles reports 8 vertices, 18 edges, 12 triangles, surface area 6 (tolerance 1e-12) and a bounding box from (0, 0, 0) to (1, 1, 1)" (ticket test `unitCubeMeasurements`) | unit tests `TriangleMesh3DTest`: `getNumberOfVertices_whenUnitCube_returns8`, `getNumberOfTriangles_whenUnitCube_returns12`, `getArea_whenUnitCube_returns6`, `getBoundingBox_whenUnitCube_returnsUnitBox`, `getNumberOfEdges_whenUnitCube_returns18` | Task 1.6, Task 3.4, Task 4.4 | text |
| 2 | "AC2 (R2). A mesh built with normals, RGB colours and one set of texture coordinates returns the same values per vertex; a mesh built without them reports each attribute as not available" (ticket test `attributesAreKeptOrAbsent`) | unit tests `constructor_whenAttributesProvided_keepsValuesPerVertex`, `constructor_whenNoAttributes_reportsAttributesNotAvailable` | Task 1.6 | text |
| 3 | "AC3 (R3). Each invalid input of R3 throws `IllegalArgumentException`: indices of length 4; index 8 on an 8-vertex mesh; index -1; coordinates of length 7; a normals array of length 21 on an 8-vertex mesh" (ticket test `invalidDataIsRejected`) | unit tests `constructor_whenIndicesLengthIsNotMultipleOf3_throwsIllegalArgumentException`, `..._whenIndexIsNotLowerThanNumberOfVertices_...`, `..._whenIndexIsNegative_...`, `..._whenCoordinatesLengthIsNotMultipleOf3_...`, `..._whenNormalsLengthDoesNotMatch_...` | Task 1.6 | text |
| 4 | "AC4 (R4). The 12 triangles of the unit cube given as a `List<Triangle3D>` (36 points) produce a mesh with 8 vertices and 12 triangles with tolerance 0; converting it back gives 12 triangles with the same vertices in the same winding order" (ticket test `fromAndToTriangles`) | unit tests `fromTriangles_whenUnitCubeAndZeroTolerance_returns8VerticesAnd12Triangles`, `toTriangles_whenBuiltFromTriangles_returnsSameVerticesInSameOrder`, `fromTriangles_whenTolerancePositive_mergesCloseVertices` | Task 3.4 | text |
| 5 | "AC5 (R5). The unit cube is manifold and closed, has 0 boundary edges, 1 connected component, and every vertex has between 3 and 6 adjacent triangles. A flat 2×2 grid of quads (9 vertices, 8 triangles) is manifold, not closed and has 8 boundary edges. Two cubes that do not touch give 2 connected components. Three triangles sharing one edge are reported as not manifold" (ticket test `adjacencyQueries`) | unit tests in `TriangleMeshAdjacencyTest` and `TriangleMesh3DTest` (`isManifold_whenUnitCube_returnsTrue`, `isClosed_whenGrid_returnsFalse`, `getBoundaryEdges_whenGrid_returns8Edges`, `getNumberOfConnectedComponents_whenTwoCubes_returns2`, `isManifold_whenThreeTrianglesShareEdge_returnsFalse`, `getVertexTriangles_whenUnitCube_returnsBetween3And6`, ...) | Task 2.3, Task 4.4 | text |
| 6 | "AC6 (R6). On the unit cube every computed vertex normal has norm 1 (tolerance 1e-12) and points away from the centre (0.5, 0.5, 0.5)" (ticket test `computedNormals`) | unit test `computeVertexNormals_whenUnitCube_returnsUnitNormalsPointingOutwards` | Task 3.4 | text |
| 7 | "AC7 (R7). `copy()` returns a mesh with equal arrays that do not share storage with the original: changing a coordinate of the copy leaves the original unchanged" (ticket test `copyIsDeep`) | unit tests `copy_whenCalled_returnsEqualArrays`, `copy_whenCopyIsModified_originalIsUnchanged`, plus `copyFrom`/`copyTo`/copy constructor/serialization tests | Task 1.6, Task 4.4 | text |
| 8 | "AC8 (R1, R5). Adjacency of a grid mesh with 200 000 triangles is built in under 5 s on the CI runner" (ticket test `adjacencyOfLargeMesh`) | performance: unit test `getNumberOfEdges_whenGridHas200000Triangles_buildsAdjacencyWithinTimeout` with `@Timeout(5)` | Task 4.4 | text |
| 9 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `meshes.adoc` (new, added to `nav.adoc`), `triangles-polygons.adoc` (update: link to the new page), `whats-new.adoc` (update); content: data-model, uml-class, api, figures; formats: Mermaid for diagrams, SVG for figures. Verification: the documentation build reports no warnings and the new page is in `nav.adoc`" | `/iru-update-docs`, then the Antora build and `npm run validate:mermaid` with no warnings | Task 5 | none |

## Current code state

- **Packages:** `com.irurueta.geometry` with sub-packages `distortion`, `estimators` and `refiners`, each with a
  `package-info.java`. `com.irurueta.geometry.mesh` does not exist.
- **`Triangle3D`** (`src/main/java/com/irurueta/geometry/Triangle3D.java`): `Serializable, Copyable<Triangle3D>`, three
  `Point3D` fields, static `area(Point3D, Point3D, Point3D)`. `getOrientation()` throws `CoincidentPointsException` for
  degenerate triangles, so the mesh computes normals from its arrays instead.
- **`Copyable<T>`** (`Copyable.java`): contract R1 to R8 in its Javadoc (deep and exact copy, `copyFrom` replaces nested
  arrays, `IllegalArgumentException` for another concrete class, `NullPointerException` for `null`, self copy has no
  effect, public copy constructor). Entities declare no `equals`/`hashCode`. Recent classes declare
  `private static final long serialVersionUID = 1L`.
- **`Box3D`**: `Box3D(Point3D lo, Point3D hi)` and `setBounds(loX, loY, loZ, hiX, hiY, hiZ)`.
- **`KDTree3D(Collection<Point3D>)`**: throws `IllegalArgumentException` for fewer than 3 points.
  `locateNear(pt, r, int[] list, nmax)` returns at most `nmax` indices, so the caller must retry with a larger list when
  the result equals `nmax`.
- **`NotAvailableException`** (checked, extends `GeometryException`) exists in `com.irurueta.geometry`.
- **Dependencies:** `irurueta-sorting` 1.4.2 has `Sorter.sortWithIndices(long[])`. No irurueta dependency has a mesh,
  half-edge or union-find structure, so those are written here.
- **Tests:** `src/test/java/com/irurueta/geometry/SerializationHelper` is public and is imported by the tests of the
  `distortion` package. JUnit `@Timeout` is already in use.
- **Docs:** `docs/` (Antora, module ROOT) with the Mermaid extension and MathJax. `nav.adoc` lists entity pages under
  "Geometric entities". `whats-new.adoc` has an `== Unreleased` section and `CHANGELOG.md` has `## [Unreleased]`.
  Figures are SVG files in `docs/modules/ROOT/images/`.
- **Working tree:** `.secrets.baseline` and `docs/package-lock.json` have uncommitted changes of the user. Do not revert
  or edit them by hand.

## Implementation steps

Rules for every task:
- Follow `CLAUDE.md`: no `m` prefixes, members ordered by visibility, `final var`, test names
  `methodBeingTested_whenCondition_expectedResult`, package-private tests, private helpers, no `volatile`, every
  constructor documented, license header (`Copyright (C) 2026 Alberto Irurueta Carro`).
- Class Javadoc says that instances are not thread-safe.
- Run tests through the `iru-gate-runner` agent, for example
  `Agent({description: "Run tests for TriangleMesh3DTest", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"TriangleMesh3DTest\"}) ..."})`.
- Check Javadoc of private members with `mvn javadoc:javadoc -Dshow=private`.
- Never commit `src/main/resources/com/irurueta/geometry/build-info.properties`.

### Group 1 — Mesh storage

Parallelizable: yes (single task)

- [x] **Task 1. Add `TriangleMesh3D` with storage, attributes, validation and copy** _(java)_ — files: mesh/package-info.java, TriangleMesh3D.java, MeshTestData.java, TriangleMesh3DTest.java; 100% instruction coverage of TriangleMesh3D; `mvn verify` Checkstyle/PMD/CPD/SpotBugs/Javadoc clean; full suite 9008 tests pass.
  - [x] Task 1.1. Create `src/main/java/com/irurueta/geometry/mesh/package-info.java` describing the package, the array
    layout and the link to the future docs page
    (`https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/meshes.html`).
  - [x] Task 1.2. Create `src/main/java/com/irurueta/geometry/mesh/TriangleMesh3D.java`:
    `public class TriangleMesh3D implements Serializable, Copyable<TriangleMesh3D>` with `serialVersionUID = 1L`.
    - Constants: `COORDINATES_PER_VERTEX = 3`, `VERTICES_PER_TRIANGLE = 3`, `NORMAL_COMPONENTS = 3`,
      `TEXTURE_COMPONENTS = 2`, `MIN_COLOR_COMPONENTS = 1`, `MAX_COLOR_COMPONENTS = 4`.
    - Fields: `double[] coordinates` (x, y, z per vertex), `int[] indices` (three per triangle),
      `double[] normals` (or `null`), `float[] colors` (or `null`), `int colorComponents` (0 when there are no colours),
      `float[] textureCoordinates` (or `null`), `float[] textureCoordinates2` (or `null`).
    - Constructors:

      ```java
      public TriangleMesh3D()                                   // empty mesh: zero-length arrays
      public TriangleMesh3D(double[] coordinates, int[] indices)
      public TriangleMesh3D(double[] coordinates, int[] indices, double[] normals, float[] colors,
                            int colorComponents, float[] textureCoordinates, float[] textureCoordinates2)
      public TriangleMesh3D(TriangleMesh3D other)                // copy constructor
      ```

      Input arrays are copied. `null` attributes mean "absent". `null` coordinates or indices throw
      `NullPointerException`.
  - [x] Task 1.3. Validation in one private method used by constructors and setters. It throws
    `IllegalArgumentException` and leaves the mesh unchanged when:
    - `coordinates.length % 3 != 0` or `indices.length % 3 != 0`;
    - an index is negative or not lower than the number of vertices;
    - `normals.length != 3 * numberOfVertices`, `colors.length != colorComponents * numberOfVertices`, or a texture
      array length is not `2 * numberOfVertices`;
    - colours are given and `colorComponents` is not between 1 and 4.
  - [x] Task 1.4. Accessors and setters:
    - `getNumberOfVertices()`, `getNumberOfTriangles()`.
    - Copies of whole arrays: `getCoordinates()`, `getIndices()`, `getNormals()`, `getColors()`,
      `getColorComponents()`, `getTextureCoordinates()`, `getTextureCoordinates2()` (attributes return `null` when
      absent).
    - `areNormalsAvailable()`, `areColorsAvailable()`, `areTextureCoordinatesAvailable()`,
      `areTextureCoordinates2Available()`.
    - Per element: `getVertex(int vertex)` (new `InhomogeneousPoint3D`), `vertex(int vertex, Point3D result)`,
      `setVertex(int vertex, double x, double y, double z)`, `setVertex(int vertex, Point3D point)`,
      `triangle(int triangle, int[] result)`, `getTriangle(int triangle)`,
      `setTriangle(int triangle, int vertex1, int vertex2, int vertex3)`. An index out of range throws
      `IllegalArgumentException`.
    - Whole arrays: `setMesh(double[] coordinates, int[] indices)` (removes all attributes),
      `setMesh(...)` with the seven arguments of the full constructor, `setCoordinates(double[])` (same number of
      vertices required), `setIndices(int[])`, `setNormals(double[])`, `setColors(float[], int colorComponents)`,
      `setTextureCoordinates(float[])`, `setTextureCoordinates2(float[])`. `null` removes an attribute.
    - Add a private `invalidateAdjacency()` hook (empty for now) and call it from `setMesh`, `setIndices` and
      `setTriangle`. Task 4 fills it in.
  - [x] Task 1.5. `Copyable`: `copy()`, `copyFrom(TriangleMesh3D)`, `copyTo(TriangleMesh3D)` following R1 to R8:
    arrays are cloned and assigned (never written into the destination arrays), `null` stays `null`, another concrete
    class throws `IllegalArgumentException`, `null` throws `NullPointerException`, self copy does nothing.
  - [x] Task 1.6. Tests:
    - Create `src/test/java/com/irurueta/geometry/mesh/MeshTestData.java` (final helper, private constructor) with:
      - `cubeCoordinates()`: `v0(0,0,0) v1(1,0,0) v2(1,1,0) v3(0,1,0) v4(0,0,1) v5(1,0,1) v6(1,1,1) v7(0,1,1)`;
      - `cubeIndices()` (outward, counterclockwise seen from outside):
        `0,2,1, 0,3,2, 4,5,6, 4,6,7, 0,1,5, 0,5,4, 3,7,6, 3,6,2, 0,4,7, 0,7,3, 1,2,6, 1,6,5`;
      - `gridCoordinates(int columns, int rows)` and `gridIndices(int columns, int rows)` (flat grid of quads on
        `z = 0`, two triangles per quad);
      - `twoCubesCoordinates()`/`twoCubesIndices()` (the cube and a copy translated by `(3, 0, 0)`);
      - `sharedEdgeCoordinates()`/`sharedEdgeIndices()` (triangles `0,1,2`, `0,1,3`, `0,1,4`).
    - Create `src/test/java/com/irurueta/geometry/mesh/TriangleMesh3DTest.java` covering AC1 (vertices and triangles),
      AC2, AC3, AC7, the setters (including that a failed setter leaves the mesh unchanged), the empty mesh, `copyFrom`
      and `copyTo` (same values, `null`, self, subclass), the copy constructor and serialization with
      `com.irurueta.geometry.SerializationHelper`.

### Group 2 — Adjacency structure, measurements and conversion

Parallelizable: yes (Task 2 only creates new files; Task 3 edits `TriangleMesh3D.java` and `TriangleMesh3DTest.java`;
neither edits `MeshTestData.java`)

- [x] **Task 2. Add the package-private `TriangleMeshAdjacency`** _(java)_ — files: mesh/TriangleMeshAdjacency.java, TriangleMeshAdjacencyTest.java (14 tests, 99% line coverage); `mvn clean install` quality gates clean; Sorter.sortWithIndices(long[]) builds 200 000 triangles in about 0.14 s.
  - [x] Task 2.1. Create `src/main/java/com/irurueta/geometry/mesh/TriangleMeshAdjacency.java`:
    `final class TriangleMeshAdjacency implements Serializable`, built by
    `TriangleMeshAdjacency(int[] indices, int numberOfVertices)` (reads the indices, keeps no reference) and with a
    copy constructor that clones every array. Half-edge `h = 3 * t + k` goes from `indices[h]` to
    `indices[3 * t + (k + 1) % 3]`. Arrays:

    | Field | Length | Content |
    |---|---|---|
    | `edgeVertices` | `2 * E` | `(lower, higher)` vertex of each edge, sorted by lower and then higher |
    | `edgeOffsets` | `E + 1` | start of each edge in `edgeHalfEdges` |
    | `edgeHalfEdges` | valid half-edges | half-edges of each edge (triangle is `h / 3`) |
    | `halfEdgeEdges` | `3 * T` | edge of each half-edge, `-1` for skipped triangles |
    | `vertexOffsets` | `V + 1` | start of each vertex in `vertexTriangles` |
    | `vertexTriangles` | valid corners | triangles around each vertex |
    | `triangleComponents` | `T` | component of each triangle, `-1` for skipped triangles |

    Scalars: `numberOfBoundaryEdges`, `numberOfComponents`, `manifold`.
  - [x] Task 2.2. Build algorithm, linear except for one sort:
    - skip triangles that repeat a vertex index;
    - one `long` key per half-edge, `((long) lower << 32) | higher`; sort with
      `Sorter.sortWithIndices(long[])` of irurueta-sorting and group equal keys into edges. If AC8 cannot be met with
      it, replace it with a counting sort by lower vertex, justify it in a comment and report it to the user as a
      limitation of irurueta-sorting;
    - `vertexTriangles` with a counting sort over the indices;
    - components with a union-find over triangles in `int[]` (written here: no irurueta dependency has one), joining
      all the triangles of each edge; labels are numbered from 0 in order of first triangle;
    - `manifold`: no edge with more than two half-edges, and for every vertex its triangles are one group when joined
      through the edges that contain that vertex. `true` when there are no valid triangles.
  - [x] Task 2.3. Package-private queries used by Task 4: `getNumberOfEdges()`, `getEdgeVertices()` (copy),
    `findEdge(int vertex1, int vertex2)` (binary search, `-1` if absent), `getEdgeTriangles(int edge)`,
    `getVertexTriangles(int vertex)`, `getVertexNeighbors(int vertex)` (sorted, no repeats),
    `getBoundaryEdges()` (two vertices per edge with exactly one triangle), `getNumberOfBoundaryEdges()`,
    `isManifold()`, `isClosed()` (at least one edge and no boundary edge), `getNumberOfComponents()`,
    `getTriangleComponents()` (copy).
    Tests in `src/test/java/com/irurueta/geometry/mesh/TriangleMeshAdjacencyTest.java` with `MeshTestData`:
    - cube: 18 edges, 0 boundary edges, manifold, closed, 1 component, 3 to 6 triangles per vertex (`v0` and `v6`
      have 6, the other six have 4), neighbours of `v5` are `{0, 1, 4, 6}`, edge `(0, 2)` has triangles `{0, 1}`;
    - 2×2 grid: 9 vertices, 8 triangles, 16 edges, 8 boundary edges, manifold, not closed;
    - two cubes: 2 components, 36 edges;
    - three triangles on one edge: not manifold, edge `(0, 1)` has 3 triangles, 6 boundary edges;
    - two triangles that share only one vertex: not manifold, 2 components;
    - a triangle with a repeated index is skipped; no triangles at all: 0 edges, manifold, not closed, 0 components;
    - copy constructor shares no array; serialization round trip.

- [x] **Task 3. Add measurements and conversion from and to `List<Triangle3D>`** _(java)_ — files: TriangleMesh3D.java, TriangleMesh3DTest.java (100% line coverage); `mvn clean install` clean, full suite 9044 tests pass.
  - [x] Task 3.1. Measurements in `TriangleMesh3D`, computed from the arrays on every call (no cache):
    - `double getArea()`: sum of `0.5 * |(b - a) × (c - a)|`;
    - `Box3D getBoundingBox()` and `void boundingBox(Box3D result)`: minimum and maximum of all vertices;
      `NotAvailableException` when the mesh has no vertices;
    - `double[] getTriangleNormals()` (three values per triangle) and `void triangleNormal(int triangle, double[] result)`:
      unit normal `(b - a) × (c - a)`, or the zero vector when its norm is 0;
    - `double[] computeVertexNormals()` (three values per vertex): add the unnormalised cross product of every triangle
      (twice its area times its normal) to its three vertices, then normalise; a vertex with no contribution gets the
      zero vector. The stored normals attribute is not modified.
  - [x] Task 3.2. `public static TriangleMesh3D fromTriangles(List<Triangle3D> triangles)` (tolerance 0) and
    `fromTriangles(List<Triangle3D> triangles, double tolerance)`:
    - negative or `NaN` tolerance throws `IllegalArgumentException`; an empty list gives an empty mesh;
    - points are read with `getInhomX()`, `getInhomY()`, `getInhomZ()` in triangle order (`vertex1`, `vertex2`,
      `vertex3`);
    - tolerance 0: exact merge with a `HashMap` keyed by a private record of the three coordinates (`-0.0` normalised
      to `0.0`), which is linear and needs no tree;
    - tolerance above 0: `KDTree3D` over all the points and `locateNear`, visiting points in input order; a point
      without index becomes a new vertex and every point without index within the tolerance takes that index. When
      `locateNear` returns `nmax`, repeat with a larger list. Document in the Javadoc that the merge is greedy, keeps
      the coordinates of the first point and keeps collapsed triangles.
  - [x] Task 3.3. `public List<Triangle3D> toTriangles()`: one `Triangle3D` per triangle, in order, each with three new
    `InhomogeneousPoint3D` (no point shared between triangles). Attributes are not converted.
  - [x] Task 3.4. Tests in `TriangleMesh3DTest`: AC1 (area 6 and box `(0,0,0)`–`(1,1,1)`, tolerance `1e-12`), AC4, AC6
    (norm 1 within `1e-12`, positive dot product with `vertex - (0.5, 0.5, 0.5)`), triangle normals of the cube faces,
    a zero-area triangle (zero normal, no area), bounding box of an empty mesh, merge with a positive tolerance
    (cube vertices moved by less than the tolerance still give 8 vertices), tolerance too small (more than 8 vertices),
    negative tolerance, empty list, `-0.0` and `0.0` merged, homogeneous input points.

### Group 3 — Adjacency queries of the mesh

Parallelizable: yes (single task)

- [x] **Task 4. Expose adjacency in `TriangleMesh3D` with a cache** _(java)_ — files: TriangleMesh3D.java, TriangleMesh3DTest.java; 20 tests added; 100% instruction coverage of TriangleMesh3D (branches 115/116); `mvn clean verify` Checkstyle/PMD/CPD/SpotBugs/Javadoc clean, `javadoc -Dshow=private` no warnings; full suite 9065 tests pass.
  - [x] Task 4.1. Add the field `private TriangleMeshAdjacency adjacency` (`null` until needed, serialized) and a
    private `adjacency()` that builds it on first use. `invalidateAdjacency()` sets it to `null`; confirm that
    `setMesh`, `setIndices` and `setTriangle` call it and that `setVertex`, `setCoordinates` and attribute setters do
    not. Add `public boolean isAdjacencyAvailable()`.
  - [x] Task 4.2. Public queries delegating to the cache, with Javadoc that defines edge, boundary, manifold, closed
    and component, and says how degenerate triangles are treated:
    `getNumberOfEdges()`, `getEdges()` (two vertices per edge), `getVertexTriangles(int vertex)`,
    `getVertexNeighbors(int vertex)`, `getEdgeTriangles(int vertex1, int vertex2)` (empty array when the vertices are
    not joined by an edge), `getBoundaryEdges()`, `getNumberOfBoundaryEdges()`, `isManifold()`, `isClosed()`,
    `getNumberOfConnectedComponents()`, `getTriangleComponents()`. A vertex out of range throws
    `IllegalArgumentException`.
  - [x] Task 4.3. Update the copy constructor and `copyFrom` to copy the cache with the copy constructor of
    `TriangleMeshAdjacency` (`null` stays `null`).
  - [x] Task 4.4. Tests in `TriangleMesh3DTest`: AC1 (18 edges), AC5 through the public API, AC8
    (`@Timeout(5)`, `MeshTestData.gridIndices(400, 250)` gives 200 000 triangles; check 300 650 edges and 1 300 boundary
    edges), cache built lazily, kept after `setVertex`, dropped after `setTriangle`/`setIndices`/`setMesh`, results
    updated after a change (remove one cube triangle: 3 boundary edges, not closed), copy keeps an equal and
    independent cache, serialization keeps the answers, vertex out of range.

### Group 4 — Documentation

Parallelizable: yes (single task)

- [x] **Task 5. Document the mesh** (run `/iru-update-docs target: antora`)
  - [x] Task 5.1. New page `docs/modules/ROOT/pages/meshes.adoc`, added to `docs/modules/ROOT/nav.adoc` under
    "Geometric entities" after `triangles-polygons.adoc`, with:
    - data-model: the arrays and attributes of the mesh and the adjacency arrays;
    - uml-class (Mermaid): `TriangleMesh3D`, its relation with `Triangle3D`, `Box3D` and `Copyable`;
    - api: examples of construction, attributes, conversion from and to triangles, adjacency queries, measurements,
      copy;
    - figures (SVG in `docs/modules/ROOT/images/`): manifold, boundary and non-manifold cases (three triangles on an
      edge, two fans on a vertex);
    - the definitions and the treatment of degenerate triangles chosen in this plan.
  - [x] Task 5.2. Update `docs/modules/ROOT/pages/triangles-polygons.adoc` (link to the new page) and
    `docs/modules/ROOT/pages/whats-new.adoc` (`== Unreleased`, issue #141). Add the entry to `CHANGELOG.md`
    (`## [Unreleased]`, `### Added`).
  - [x] Task 5.3. Build the docs (`npm run build` in `docs/`) and run `npm run validate:mermaid`: no warnings, and
    `meshes.adoc` is in `nav.adoc`.
