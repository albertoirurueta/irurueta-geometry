/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.geometry;

import com.irurueta.algebra.RobustPredicates;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.SplittableRandom;

/**
 * Package-private engine implementing the incremental Delaunay triangulation of a {@code d}-dimensional point set
 * ({@code 2 <= d <= 8}) using the Bowyer-Watson algorithm. It mirrors {@link DelaunayEngine3D} for any dimension.
 * <p>
 * A super-simplex (a regular simplex whose circumradius is {@link #BIG_SCALE} times the size of the bounding box of
 * the points) encloses all the points. Points are translated to the centre of their bounding box before insertion
 * so that the floating point filter of {@link RobustPredicates} stays on its fast path. Points are inserted in
 * pseudo-random order (fixed seed, so results are deterministic). For each point the simplex containing it is
 * located with a visibility walk starting at the last created simplex, then the cavity (the connected set of
 * simplices whose circumsphere strictly contains the point) is collected with a breadth first search over facet
 * adjacency, and finally the cavity is re-triangulated by connecting the point to every facet of the cavity
 * boundary.
 * <p>
 * Predicates are exact: {@link #orient(int)} delegates to {@link RobustPredicates#orientSign(double[], int)} and
 * {@link #inSphere(int, int)} to {@link RobustPredicates#inSphereSign(double[], double[], int)}. Both are
 * evaluated on reusable buffers, so the (filtered) fast path allocates nothing; only the rare exact path does.
 * Hence the cavity is star-shaped except for points lying exactly on a cavity boundary facet (duplicates or
 * cospherical/cohyperplanar configurations), which are slightly displaced ("fuzzed") up to {@link #FUZZ_ATTEMPTS}
 * times as a last resort before failing with a {@link TriangulatorException}.
 * <p>
 * Simplices are stored in dynamic arrays: {@code d + 1} vertex ids per simplex (positively oriented according to
 * {@link #orient(int)}), {@code d + 1} neighbour ids per simplex (the neighbour at position {@code i} shares the
 * facet opposite to the vertex at position {@code i}, and is -1 on the boundary of the super-simplex) and a
 * status. Slots of simplices removed from a cavity are reused by the simplices created to fill it.
 * <p>
 * As the super-simplex is finite, thin simplices along the convex hull (whose circumsphere encloses a super-simplex
 * vertex) may be missing from the result. Callers are responsible for restoring them.
 * <p>
 * The dimension is limited to {@code 8} because {@link RobustPredicates#inSphereSign(double[], double[], int)}
 * supports at most {@code RobustPredicates.MAX_SIZE - 2} dimensions.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance
 * reasons.
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * Voronoi diagrams</a> for an explanation of the algorithm.
 * </p>
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-bowyer">bib-bowyer</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-watson">bib-watson</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-shewchuk">bib-shewchuk</a>.
 * </p>
 */
final class DelaunayEngineND {

    /**
     * Minimum supported dimension.
     */
    static final int MIN_DIMENSIONS = 2;

    /**
     * Maximum supported dimension (limit of the exact in-sphere predicate).
     */
    static final int MAX_DIMENSIONS = 8;

    /**
     * Relative displacement used to fuzz degenerate points.
     */
    static final double FUZZ = 1.0e-6;

    /**
     * Scale of the super-simplex circumradius relative to the size of the bounding box of the points.
     */
    static final double BIG_SCALE = 1000.0;

    /**
     * Number of attempts to insert a degenerate point before failing.
     */
    static final int FUZZ_ATTEMPTS = 5;

    /**
     * Fixed seed so that results are deterministic.
     */
    private static final long SEED = 14921620L;

    /**
     * Initial capacity of simplex arrays.
     */
    private static final int INITIAL_CAPACITY = 64;

    /**
     * Number of dimensions.
     */
    private final int dimensions;

    /**
     * Number of vertices (and facets) of a simplex, that is, dimensions plus one.
     */
    private final int stride;

    /**
     * Number of points (excluding the super-simplex vertices).
     */
    private final int npts;

    /**
     * Coordinates (row-major, translated to the bounding box centre) of points followed by the super-simplex
     * vertices.
     */
    private final double[] coords;

    /**
     * Size of the bounding box along each dimension.
     */
    private final double[] extent;

    /**
     * Pseudo-random generator.
     */
    private final SplittableRandom random = new SplittableRandom(SEED);

    /**
     * Scratch coordinates (row-major, {@code (d + 1) * d} values) of the simplex being tested.
     */
    private final double[] simplexBuffer;

    /**
     * Scratch coordinates ({@code d} values) of the query point.
     */
    private final double[] queryBuffer;

    /**
     * Scratch vertex ids of a ridge ({@code d - 1} values).
     */
    private final int[] ridgeBuffer;

    /**
     * Maps boundary ridges (sorted {@code d - 1} vertices) of a cavity to the new simplex (times {@code d + 1}
     * plus facet position) that contains it and still waits for its sibling.
     */
    private final Map<RidgeKey, Integer> pendingRidges = new HashMap<>();

    /**
     * Vertex ids of each simplex ({@code d + 1} per simplex, positively oriented).
     */
    private int[] vertices;

    /**
     * Neighbour ids of each simplex ({@code d + 1} per simplex, -1 when none).
     */
    private int[] neighbours;

    /**
     * Status of each simplex: 1 alive, 0 removed.
     */
    private int[] status = new int[INITIAL_CAPACITY];

    /**
     * Marks used to flag simplices visited by the cavity search.
     */
    private int[] marks = new int[INITIAL_CAPACITY];

    /**
     * Number of stored simplices (tree size).
     */
    private int ntree;

    /**
     * Last created simplex, where visibility walks start.
     */
    private int last;

    /**
     * Current mark value. A simplex marked with it belongs to the cavity, with it plus one it was rejected.
     */
    private int stamp;

    /**
     * Cavity simplices.
     */
    private int[] cavity = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: vertices ({@code d + 1} per facet) of the simplex to create.
     */
    private int[] boundaryVertices;

    /**
     * Cavity boundary: simplex outside the cavity adjacent to each facet.
     */
    private int[] boundaryOutside = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: position, within the outside simplex, of the facet shared with the cavity.
     */
    private int[] boundaryOutsideFacet = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: position of the replaced vertex within the new simplex (position of its outer facet).
     */
    private int[] boundaryFacet = new int[INITIAL_CAPACITY];

    /**
     * Constructor. Computes the triangulation.
     * <p>
     * All coordinates must be finite (otherwise {@link IllegalArgumentException} is raised by the predicates).
     *
     * @param coordinates row-major coordinates of the points ({@code npts * dimensions} values).
     * @param npts        number of points.
     * @param dimensions  number of dimensions, between {@link #MIN_DIMENSIONS} and {@link #MAX_DIMENSIONS}.
     * @throws IllegalArgumentException if dimensions are out of range, the length of coordinates does not match
     *                                  the number of points or any coordinate is not finite.
     * @throws TriangulatorException    if there are no points or points are degenerate even after fuzzing.
     */
    DelaunayEngineND(final double[] coordinates, final int npts, final int dimensions)
            throws TriangulatorException {
        if (dimensions < MIN_DIMENSIONS || dimensions > MAX_DIMENSIONS) {
            throw new IllegalArgumentException("dimensions must be between " + MIN_DIMENSIONS + " and "
                    + MAX_DIMENSIONS);
        }
        if (npts < 0 || coordinates.length != npts * dimensions) {
            throw new IllegalArgumentException("coordinates length must be the number of points times dimensions");
        }
        if (npts == 0) {
            throw new TriangulatorException("no points");
        }
        this.dimensions = dimensions;
        this.stride = dimensions + 1;
        this.npts = npts;
        coords = new double[(npts + stride) * dimensions];
        extent = new double[dimensions];
        simplexBuffer = new double[stride * dimensions];
        queryBuffer = new double[dimensions];
        ridgeBuffer = new int[dimensions - 1];
        vertices = new int[stride * INITIAL_CAPACITY];
        neighbours = new int[stride * INITIAL_CAPACITY];
        boundaryVertices = new int[stride * INITIAL_CAPACITY];

        final var size = translateToCentre(coordinates);
        final var radius = BIG_SCALE * (size > 0.0 ? size : 1.0);
        setSuperSimplex(radius);

        final var perm = new int[npts];
        for (var j = 0; j < npts; j++) {
            perm[j] = j;
        }
        for (var j = npts; j > 0; j--) {
            final var k = random.nextInt(j);
            final var tmp = perm[j - 1];
            perm[j - 1] = perm[k];
            perm[k] = tmp;
        }
        for (var j = 0; j < npts; j++) {
            insertPoint(perm[j]);
        }
    }

    /**
     * Gets number of dimensions.
     *
     * @return number of dimensions.
     */
    int getDimensions() {
        return dimensions;
    }

    /**
     * Gets number of simplices stored (alive or not). Valid simplex ids go from 0 to this value minus one.
     *
     * @return number of stored simplices.
     */
    int getTreeSize() {
        return ntree;
    }

    /**
     * Indicates whether a stored simplex is alive (it belongs to the current triangulation, including the ones
     * using super-simplex vertices).
     *
     * @param s simplex id.
     * @return true if alive.
     */
    boolean isAlive(final int s) {
        return status[s] > 0;
    }

    /**
     * Indicates whether a stored simplex is alive and only uses input points (not super-simplex vertices).
     *
     * @param s simplex id.
     * @return true if it belongs to the final triangulation.
     */
    boolean isResultSimplex(final int s) {
        if (status[s] <= 0) {
            return false;
        }
        for (var i = 0; i < stride; i++) {
            if (vertices[stride * s + i] >= npts) {
                return false;
            }
        }
        return true;
    }

    /**
     * Gets a vertex id of a simplex. Vertices are positively oriented, that is, {@link #orient(int)} is positive.
     *
     * @param s simplex id.
     * @param i vertex position (0 to d).
     * @return point index (values not lower than the number of points belong to the super-simplex).
     */
    int getVertex(final int s, final int i) {
        return vertices[stride * s + i];
    }

    /**
     * Gets the neighbour of a simplex through one of its facets.
     *
     * @param s     simplex id.
     * @param facet facet position (0 to d), that is, the facet opposite to the vertex at the same position.
     * @return neighbour simplex id or -1 if the facet lies on the super-simplex boundary.
     */
    int getNeighbor(final int s, final int facet) {
        return neighbours[stride * s + facet];
    }

    /**
     * Orientation predicate of a stored simplex: exact sign of the {@code (d + 1) x (d + 1)} determinant whose
     * row {@code i} is {@code [p_i, 1]}, where {@code p_i} are the vertices of the simplex in order. It equals the
     * sign of {@code det[p_i - p_d]}, that is, of {@code d!} times the signed volume of the simplex (for
     * {@code d = 3} it is the sign of {@link DelaunayEngine3D#orient3D}). Swapping two vertices flips the sign.
     * Stored simplices are always positively oriented, so this returns +1 for alive simplices.
     * <p>
     * It delegates to {@link RobustPredicates#orientSign(double[], int)} on a reusable buffer.
     *
     * @param s simplex id.
     * @return -1, 0 or +1.
     */
    int orient(final int s) {
        loadSimplex(s, -1, -1);
        return RobustPredicates.orientSign(simplexBuffer, dimensions);
    }

    /**
     * In-sphere predicate of a point against the circumsphere of a stored simplex: exact sign of the
     * {@code (d + 2) x (d + 2)} determinant whose rows are {@code [p, |p|^2, 1]} for the simplex vertices and the
     * query point, multiplied so that for a positively oriented simplex (see {@link #orient(int)}) a positive value
     * means that the point lies strictly inside the circumsphere, negative strictly outside and zero on it.
     * <p>
     * It delegates to {@link RobustPredicates#inSphereSign(double[], double[], int)} on reusable buffers.
     *
     * @param s     simplex id.
     * @param point point index (input points followed by the super-simplex vertices).
     * @return -1, 0 or +1.
     */
    int inSphere(final int s, final int point) {
        System.arraycopy(coords, point * dimensions, queryBuffer, 0, dimensions);
        return inSphereOfQuery(s);
    }

    /**
     * Translates the points to the centre of their bounding box, storing them, and computes the extents.
     *
     * @param coordinates original coordinates.
     * @return size of the bounding box (largest extent).
     */
    private double translateToCentre(final double[] coordinates) {
        var size = 0.0;
        for (var j = 0; j < dimensions; j++) {
            var lo = coordinates[j];
            var hi = lo;
            for (var i = 1; i < npts; i++) {
                final var v = coordinates[i * dimensions + j];
                lo = Math.min(lo, v);
                hi = Math.max(hi, v);
            }
            extent[j] = hi - lo;
            size = Math.max(size, extent[j]);
            final var centre = 0.5 * (lo + hi);
            for (var i = 0; i < npts; i++) {
                coords[i * dimensions + j] = coordinates[i * dimensions + j] - centre;
            }
        }
        return size;
    }

    /**
     * Builds the regular super-simplex centred at the origin with the given circumradius and stores it as the
     * first (positively oriented) simplex.
     *
     * @param radius circumradius.
     */
    private void setSuperSimplex(final double radius) {
        // unit regular simplex: |v_i| = 1 and v_i . v_k = -1/d for i != k
        final var unit = new double[stride][dimensions];
        for (var i = 0; i < dimensions; i++) {
            var sum = 0.0;
            for (var j = 0; j < i; j++) {
                sum += unit[i][j] * unit[i][j];
            }
            unit[i][i] = Math.sqrt(1.0 - sum);
            for (var k = i + 1; k < stride; k++) {
                var dot = 0.0;
                for (var j = 0; j < i; j++) {
                    dot += unit[i][j] * unit[k][j];
                }
                unit[k][i] = (-1.0 / dimensions - dot) / unit[i][i];
            }
        }
        for (var i = 0; i < stride; i++) {
            for (var j = 0; j < dimensions; j++) {
                coords[(npts + i) * dimensions + j] = radius * unit[i][j];
            }
            vertices[i] = npts + i;
            neighbours[i] = -1;
        }
        status[0] = 1;
        ntree = 1;
        if (orient(0) < 0) {
            vertices[0] = npts + 1;
            vertices[1] = npts;
        }
    }

    /**
     * Loads into the simplex buffer the coordinates of a simplex, replacing one of its vertices by a point.
     *
     * @param s       simplex id.
     * @param replace position of the vertex to replace (-1 to replace none).
     * @param point   index of the replacement point (ignored when nothing is replaced).
     */
    private void loadSimplex(final int s, final int replace, final int point) {
        for (var i = 0; i < stride; i++) {
            final var v = i == replace ? point : vertices[stride * s + i];
            System.arraycopy(coords, v * dimensions, simplexBuffer, i * dimensions, dimensions);
        }
    }

    /**
     * Orientation sign of a simplex after replacing one of its vertices by a point. Positive when the point lies
     * on the same side of the opposite facet as the replaced vertex.
     *
     * @param s       simplex id.
     * @param replace position of the vertex to replace.
     * @param point   index of the point.
     * @return -1, 0 or +1.
     */
    private int orientReplaced(final int s, final int replace, final int point) {
        loadSimplex(s, replace, point);
        return RobustPredicates.orientSign(simplexBuffer, dimensions);
    }

    /**
     * In-sphere sign of the point stored in the query buffer against the circumsphere of a stored simplex.
     *
     * @param s simplex id.
     * @return -1, 0 or +1 (positive when inside).
     */
    private int inSphereOfQuery(final int s) {
        loadSimplex(s, -1, -1);
        return RobustPredicates.inSphereSign(simplexBuffer, queryBuffer, dimensions);
    }

    /**
     * Finds an alive simplex containing a point (possibly on its boundary) with a visibility walk starting at the
     * last created simplex. Returns -1 if none is found.
     *
     * @param point point index.
     * @return simplex id or -1.
     */
    private int locate(final int point) {
        var s = last;
        final var limit = ntree + stride;
        for (var step = 0; step < limit; step++) {
            var next = -1;
            var outside = false;
            final var offset = random.nextInt(stride);
            for (var k = 0; k < stride; k++) {
                final var i = (k + offset) % stride;
                if (orientReplaced(s, i, point) < 0) {
                    outside = true;
                    next = neighbours[stride * s + i];
                    break;
                }
            }
            if (!outside) {
                return s;
            }
            if (next < 0) {
                return -1;
            }
            s = next;
        }

        // walk did not converge (degenerate cycling): exhaustive search
        for (var t = 0; t < ntree; t++) {
            if (status[t] <= 0) {
                continue;
            }
            var inside = true;
            for (var i = 0; i < stride && inside; i++) {
                inside = orientReplaced(t, i, point) >= 0;
            }
            if (inside) {
                return t;
            }
        }
        return -1;
    }

    /**
     * Inserts a point into the triangulation.
     *
     * @param r point index.
     * @throws TriangulatorException if the point is degenerate even after fuzzing.
     */
    private void insertPoint(final int r) throws TriangulatorException {
        for (var attempt = 0; attempt < FUZZ_ATTEMPTS; attempt++) {
            if (tryInsert(r)) {
                return;
            }
            for (var j = 0; j < dimensions; j++) {
                coords[r * dimensions + j] += FUZZ * extent[j] * (random.nextDouble() - 0.5);
            }
        }
        if (tryInsert(r)) {
            return;
        }
        throw new TriangulatorException("points degenerate even after fuzzing");
    }

    /**
     * Attempts to insert a point. Nothing is modified if the point is degenerate.
     *
     * @param r point index.
     * @return true if inserted, false if degenerate.
     */
    private boolean tryInsert(final int r) {
        System.arraycopy(coords, r * dimensions, queryBuffer, 0, dimensions);
        final var start = locate(r);
        if (start < 0 || inSphereOfQuery(start) <= 0) {
            return false;
        }

        final var ncavity = collectCavity(start);
        final var nboundary = collectBoundary(ncavity, r);
        if (nboundary < 0) {
            return false;
        }
        fillCavity(r, ncavity, nboundary);
        return true;
    }

    /**
     * Collects with a breadth first search over facet adjacency the simplices whose circumsphere strictly
     * contains the point stored in the query buffer.
     *
     * @param start simplex containing the point.
     * @return number of simplices in {@link #cavity}.
     */
    private int collectCavity(final int start) {
        stamp += 2;
        var ncavity = 0;
        cavity = ensureCapacity(cavity, 1);
        cavity[ncavity++] = start;
        marks[start] = stamp;
        var head = 0;
        while (head < ncavity) {
            final var s = cavity[head++];
            for (var i = 0; i < stride; i++) {
                final var n = neighbours[stride * s + i];
                if (n < 0 || marks[n] >= stamp) {
                    continue;
                }
                if (inSphereOfQuery(n) > 0) {
                    marks[n] = stamp;
                    cavity = ensureCapacity(cavity, ncavity + 1);
                    cavity[ncavity++] = n;
                } else {
                    marks[n] = stamp + 1;
                }
            }
        }
        return ncavity;
    }

    /**
     * Collects the facets of the cavity boundary and checks that the cavity is star-shaped with respect to the
     * point.
     *
     * @param ncavity number of simplices in the cavity.
     * @param point   index of the point being inserted.
     * @return number of boundary facets, or -1 if the point sees some boundary facet from its wrong side or
     * coplanar (degenerate).
     */
    private int collectBoundary(final int ncavity, final int point) {
        var nboundary = 0;
        for (var c = 0; c < ncavity; c++) {
            final var s = cavity[c];
            for (var i = 0; i < stride; i++) {
                final var n = neighbours[stride * s + i];
                if (n >= 0 && marks[n] == stamp) {
                    continue;
                }
                if (orientReplaced(s, i, point) <= 0) {
                    return -1;
                }
                nboundary++;
            }
        }

        ensureBoundaryCapacity(nboundary);
        var b = 0;
        for (var c = 0; c < ncavity; c++) {
            final var s = cavity[c];
            for (var i = 0; i < stride; i++) {
                final var n = neighbours[stride * s + i];
                if (n >= 0 && marks[n] == stamp) {
                    continue;
                }
                boundaryFacet[b] = i;
                boundaryOutside[b] = n;
                var outsideFacet = -1;
                if (n >= 0) {
                    for (var k = 0; k < stride; k++) {
                        if (neighbours[stride * n + k] == s) {
                            outsideFacet = k;
                            break;
                        }
                    }
                }
                boundaryOutsideFacet[b] = outsideFacet;
                for (var k = 0; k < stride; k++) {
                    boundaryVertices[stride * b + k] = vertices[stride * s + k];
                }
                b++;
            }
        }
        return nboundary;
    }

    /**
     * Replaces the cavity by the simplices connecting the new point to each boundary facet, and links them.
     *
     * @param r         new point index.
     * @param ncavity   number of simplices in the cavity.
     * @param nboundary number of boundary facets.
     */
    private void fillCavity(final int r, final int ncavity, final int nboundary) {
        for (var c = 0; c < ncavity; c++) {
            status[cavity[c]] = 0;
        }

        pendingRidges.clear();
        for (var b = 0; b < nboundary; b++) {
            final var facet = boundaryFacet[b];
            boundaryVertices[stride * b + facet] = r;

            final int s;
            if (b < ncavity) {
                s = cavity[b];
            } else {
                ensureSimplexCapacity();
                s = ntree++;
            }
            for (var k = 0; k < stride; k++) {
                vertices[stride * s + k] = boundaryVertices[stride * b + k];
            }
            status[s] = 1;
            last = s;

            // facet opposite to the new point is shared with the simplex outside the cavity
            final var out = boundaryOutside[b];
            neighbours[stride * s + facet] = out;
            if (out >= 0) {
                neighbours[stride * out + boundaryOutsideFacet[b]] = s;
            }

            // remaining facets contain the new point and are shared with sibling new simplices
            for (var k = 0; k < stride; k++) {
                if (k == facet) {
                    continue;
                }
                neighbours[stride * s + k] = -1;
                // ridge of the cavity boundary facet opposite to vertex k: the remaining non-new vertices
                var n = 0;
                for (var m = 0; m < stride; m++) {
                    if (m != facet && m != k) {
                        ridgeBuffer[n++] = vertices[stride * s + m];
                    }
                }
                Arrays.sort(ridgeBuffer);
                final var ridgeKey = new RidgeKey(ridgeBuffer);
                final var other = pendingRidges.remove(ridgeKey);
                if (other == null) {
                    pendingRidges.put(ridgeKey, stride * s + k);
                } else {
                    neighbours[stride * s + k] = other / stride;
                    neighbours[other] = s;
                }
            }
        }
    }

    /**
     * Ensures capacity of an int array to hold the given number of elements.
     *
     * @param array array.
     * @param size  required number of elements.
     * @return same array or a bigger copy.
     */
    private static int[] ensureCapacity(final int[] array, final int size) {
        return size > array.length ? Arrays.copyOf(array, Math.max(size, array.length * 2)) : array;
    }

    /**
     * Ensures capacity of the cavity boundary arrays.
     *
     * @param size required number of facets.
     */
    private void ensureBoundaryCapacity(final int size) {
        boundaryVertices = ensureCapacity(boundaryVertices, stride * size);
        boundaryOutside = ensureCapacity(boundaryOutside, size);
        boundaryOutsideFacet = ensureCapacity(boundaryOutsideFacet, size);
        boundaryFacet = ensureCapacity(boundaryFacet, size);
    }

    /**
     * Ensures there is room to store one more simplex.
     */
    private void ensureSimplexCapacity() {
        if (ntree == status.length) {
            final var capacity = status.length * 2;
            status = Arrays.copyOf(status, capacity);
            marks = Arrays.copyOf(marks, capacity);
            vertices = Arrays.copyOf(vertices, stride * capacity);
            neighbours = Arrays.copyOf(neighbours, stride * capacity);
        }
    }

    /**
     * Key of a ridge (a face of dimension {@code d - 2}) made of its sorted vertex ids.
     */
    private static final class RidgeKey {

        /**
         * Sorted vertex ids.
         */
        private final int[] ids;

        /**
         * Hash code of the ids.
         */
        private final int hash;

        /**
         * Constructor.
         *
         * @param sorted sorted vertex ids (copied).
         */
        private RidgeKey(final int[] sorted) {
            ids = sorted.clone();
            hash = Arrays.hashCode(ids);
        }

        /**
         * Computes the hash code.
         *
         * @return hash code.
         */
        @Override
        public int hashCode() {
            return hash;
        }

        /**
         * Checks equality of the sorted vertex ids.
         *
         * @param obj other object.
         * @return true if equal.
         */
        @Override
        public boolean equals(final Object obj) {
            return obj instanceof RidgeKey other && Arrays.equals(ids, other.ids);
        }
    }
}
