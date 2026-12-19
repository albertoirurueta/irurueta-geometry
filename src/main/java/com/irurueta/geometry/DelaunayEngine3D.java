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

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.SplittableRandom;

/**
 * Package-private engine implementing the incremental Delaunay tetrahedralization of a 3D point set using the
 * Bowyer-Watson algorithm.
 * <p>
 * A super-tetrahedron (scaled by {@link #BIG_SCALE} relative to the bounding box of the points) encloses all the
 * points. Points are inserted in pseudo-random order (fixed seed, so results are deterministic). For each point
 * the tetrahedron containing it is located with a visibility walk starting at the last created tetrahedron, then
 * the cavity (the connected set of tetrahedra whose circumsphere strictly contains the point) is collected with a
 * breadth first search over face adjacency, and finally the cavity is re-triangulated by connecting the point to
 * every face of the cavity boundary. Adjacency between tetrahedra is kept so that no hashing of faces is needed to
 * walk or to collect cavities.
 * <p>
 * Points that cannot be inserted robustly (duplicates, or points whose cavity is not star-shaped because they are
 * cospherical or coplanar with existing tetrahedra) are slightly displaced ("fuzzed") up to
 * {@link #FUZZ_ATTEMPTS} times before failing with a {@link TriangulatorException}.
 * <p>
 * Tetrahedra are stored in dynamic arrays: four vertex ids per tetrahedron (positively oriented according to
 * {@link #orient3D}), four neighbour ids per tetrahedron (the neighbour at position {@code i} shares the face
 * opposite to the vertex at position {@code i}, and is -1 on the boundary of the super-tetrahedron) and a status.
 * Slots of tetrahedra removed from a cavity are reused by the tetrahedra created to fill it.
 * <p>
 * As the super-tetrahedron is finite, thin tetrahedra along the convex hull (whose circumsphere encloses a
 * super-tetrahedron vertex) may be missing from the result, even all of them for nearly coplanar points. Callers are responsible for
 * restoring them ({@link DelaunayTetrahedralizer3D} completes the hull and, if nothing is left, computes the
 * tetrahedralization again by gift wrapping).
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
final class DelaunayEngine3D {

    /**
     * Relative displacement used to fuzz degenerate points.
     */
    static final double FUZZ = 1.0e-6;

    /**
     * Scale of the super-tetrahedron relative to the bounding box of the points.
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
     * Initial capacity of tetrahedron arrays.
     */
    private static final int INITIAL_CAPACITY = 64;

    /**
     * Number of vertices (and faces) of a tetrahedron.
     */
    private static final int N = 4;

    /**
     * Number of points (excluding the 4 super-tetrahedron vertices).
     */
    private final int npts;

    /**
     * X coordinates of points followed by the 4 super-tetrahedron vertices.
     */
    private final double[] xs;

    /**
     * Y coordinates of points followed by the 4 super-tetrahedron vertices.
     */
    private final double[] ys;

    /**
     * Z coordinates of points followed by the 4 super-tetrahedron vertices.
     */
    private final double[] zs;

    /**
     * Size of the bounding box along X.
     */
    private final double delx;

    /**
     * Size of the bounding box along Y.
     */
    private final double dely;

    /**
     * Size of the bounding box along Z.
     */
    private final double delz;

    /**
     * Pseudo-random generator.
     */
    private final SplittableRandom random = new SplittableRandom(SEED);

    /**
     * Scratch X coordinates of the 4 vertices of a tetrahedron being tested.
     */
    private final double[] cx = new double[N];

    /**
     * Scratch Y coordinates of the 4 vertices of a tetrahedron being tested.
     */
    private final double[] cy = new double[N];

    /**
     * Scratch Z coordinates of the 4 vertices of a tetrahedron being tested.
     */
    private final double[] cz = new double[N];

    /**
     * Maps boundary edges (sorted pair of vertices) of a cavity to the new tetrahedron (times 4 plus face
     * position) that contains it and still waits for its sibling.
     */
    private final Map<Long, Integer> pendingEdges = new HashMap<>();

    /**
     * Vertex ids of each tetrahedron (4 per tetrahedron, positively oriented).
     */
    private int[] vertices = new int[N * INITIAL_CAPACITY];

    /**
     * Neighbour ids of each tetrahedron (4 per tetrahedron, -1 when none).
     */
    private int[] neighbours = new int[N * INITIAL_CAPACITY];

    /**
     * Status of each tetrahedron: 1 alive, 0 removed.
     */
    private int[] status = new int[INITIAL_CAPACITY];

    /**
     * Marks used to flag tetrahedra visited by the cavity search.
     */
    private int[] marks = new int[INITIAL_CAPACITY];

    /**
     * Number of stored tetrahedra (tree size).
     */
    private int ntree;

    /**
     * Last created tetrahedron, where visibility walks start.
     */
    private int last;

    /**
     * Current mark value. A tetrahedron marked with it belongs to the cavity, with it plus one it was rejected.
     */
    private int stamp;

    /**
     * Cavity tetrahedra.
     */
    private int[] cavity = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: vertices (4 per face) of the tetrahedron to create.
     */
    private int[] boundaryVertices = new int[N * INITIAL_CAPACITY];

    /**
     * Cavity boundary: tetrahedron outside the cavity adjacent to each face.
     */
    private int[] boundaryOutside = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: position, within the outside tetrahedron, of the face shared with the cavity.
     */
    private int[] boundaryOutsideFace = new int[INITIAL_CAPACITY];

    /**
     * Cavity boundary: position of the replaced vertex within the new tetrahedron (position of its outer face).
     */
    private int[] boundaryFace = new int[INITIAL_CAPACITY];

    /**
     * Constructor. Computes the tetrahedralization.
     *
     * @param x X coordinates of points.
     * @param y Y coordinates of points.
     * @param z Z coordinates of points.
     * @throws IllegalArgumentException if arrays have different lengths.
     * @throws TriangulatorException    if there are no points or points are degenerate even after fuzzing.
     */
    DelaunayEngine3D(final double[] x, final double[] y, final double[] z) throws TriangulatorException {
        if (x.length != y.length || x.length != z.length) {
            throw new IllegalArgumentException("coordinates must have the same length");
        }
        npts = x.length;
        if (npts == 0) {
            throw new TriangulatorException("no points");
        }
        xs = Arrays.copyOf(x, npts + N);
        ys = Arrays.copyOf(y, npts + N);
        zs = Arrays.copyOf(z, npts + N);
        var xl = x[0];
        var xh = x[0];
        var yl = y[0];
        var yh = y[0];
        var zl = z[0];
        var zh = z[0];
        for (var j = 1; j < npts; j++) {
            xl = Math.min(xl, x[j]);
            xh = Math.max(xh, x[j]);
            yl = Math.min(yl, y[j]);
            yh = Math.max(yh, y[j]);
            zl = Math.min(zl, z[j]);
            zh = Math.max(zh, z[j]);
        }
        delx = xh - xl;
        dely = yh - yl;
        delz = zh - zl;
        final var size = Math.max(delx, Math.max(dely, delz));
        final var big = BIG_SCALE * (size > 0.0 ? size : 1.0);
        final var xc = 0.5 * (xl + xh);
        final var yc = 0.5 * (yl + yh);
        final var zc = 0.5 * (zl + zh);
        // vertices of a regular tetrahedron, positively oriented
        setSuperVertex(npts, xc + big, yc + big, zc + big);
        setSuperVertex(npts + 1, xc + big, yc - big, zc - big);
        setSuperVertex(npts + 2, xc - big, yc + big, zc - big);
        setSuperVertex(npts + 3, xc - big, yc - big, zc + big);
        storeTetrahedron(npts, npts + 1, npts + 2, npts + 3);
        for (var i = 0; i < N; i++) {
            neighbours[i] = -1;
        }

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
     * Gets number of tetrahedra stored (alive or not). Valid tetrahedron ids go from 0 to this value minus one.
     *
     * @return number of stored tetrahedra.
     */
    int getTreeSize() {
        return ntree;
    }

    /**
     * Indicates whether a stored tetrahedron is alive (it belongs to the current tetrahedralization, including
     * the ones using super-tetrahedron vertices).
     *
     * @param t tetrahedron id.
     * @return true if alive.
     */
    boolean isAlive(final int t) {
        return status[t] > 0;
    }

    /**
     * Indicates whether a stored tetrahedron is alive and only uses input points (not super-tetrahedron
     * vertices).
     *
     * @param t tetrahedron id.
     * @return true if it belongs to the final tetrahedralization.
     */
    boolean isResultTetrahedron(final int t) {
        return status[t] > 0 && vertices[N * t] < npts && vertices[N * t + 1] < npts
                && vertices[N * t + 2] < npts && vertices[N * t + 3] < npts;
    }

    /**
     * Gets a vertex id of a tetrahedron. Vertices are positively oriented, that is, {@link #orient3D} of the
     * four vertices (in order) is positive.
     *
     * @param t tetrahedron id.
     * @param i vertex position (0 to 3).
     * @return point index (values not lower than the number of points belong to the super-tetrahedron).
     */
    int getVertex(final int t, final int i) {
        return vertices[N * t + i];
    }

    /**
     * Gets the neighbour of a tetrahedron through one of its faces.
     *
     * @param t    tetrahedron id.
     * @param face face position (0 to 3), that is, the face opposite to the vertex at the same position.
     * @return neighbour tetrahedron id or -1 if the face lies on the super-tetrahedron boundary.
     */
    int getNeighbor(final int t, final int face) {
        return neighbours[N * t + face];
    }

    /**
     * Orientation predicate: determinant of the 3x3 matrix whose rows are {@code a - d}, {@code b - d} and
     * {@code c - d}, that is, {@code (a - d) . ((b - d) x (c - d))}, which is six times the signed volume of the
     * tetrahedron (a, b, c, d).
     * <p>
     * Sign convention: the result is positive when d lies on the negative side of the plane through a, b and c
     * oriented with the normal {@code (b - a) x (c - a)} (right hand rule), that is, when a, b and c are seen
     * counter-clockwise from the side opposite to d. For instance, a = (1, 0, 0), b = (0, 1, 0), c = (0, 0, 1)
     * and d = (0, 0, 0) give +1. It is negative when d is on the other side and zero when the four points are
     * coplanar. Swapping any two points flips the sign. A tetrahedron is "positively oriented" when this value
     * is positive.
     *
     * @param ax X coordinate of a.
     * @param ay Y coordinate of a.
     * @param az Z coordinate of a.
     * @param bx X coordinate of b.
     * @param by Y coordinate of b.
     * @param bz Z coordinate of b.
     * @param cx X coordinate of c.
     * @param cy Y coordinate of c.
     * @param cz Z coordinate of c.
     * @param dx X coordinate of d.
     * @param dy Y coordinate of d.
     * @param dz Z coordinate of d.
     * @return orientation determinant.
     */
    static double orient3D(final double ax, final double ay, final double az,
                           final double bx, final double by, final double bz,
                           final double cx, final double cy, final double cz,
                           final double dx, final double dy, final double dz) {
        final var adx = ax - dx;
        final var ady = ay - dy;
        final var adz = az - dz;
        final var bdx = bx - dx;
        final var bdy = by - dy;
        final var bdz = bz - dz;
        final var cdx = cx - dx;
        final var cdy = cy - dy;
        final var cdz = cz - dz;
        return adx * (bdy * cdz - bdz * cdy) + ady * (bdz * cdx - bdx * cdz) + adz * (bdx * cdy - bdy * cdx);
    }

    /**
     * Determinant based in-sphere predicate. For a positively oriented tetrahedron (a, b, c, d), that is,
     * {@link #orient3D} of the four points is positive, the result is positive when point e lies strictly inside
     * the circumsphere, negative when outside and zero when on it. If the tetrahedron is negatively oriented,
     * the signs are reversed.
     * <p>
     * Derivation: a point p lies on the sphere through a, b, c and d when the 5x5 determinant of the rows
     * {@code (x, y, z, x^2 + y^2 + z^2, 1)} of the five points vanishes. Subtracting the row of e from the
     * other four (translation to the query point, which reduces cancellation) and expanding along the last
     * column leaves the 4x4 determinant of the rows {@code (px, py, pz, px^2 + py^2 + pz^2)} with
     * {@code p = a - e, b - e, c - e, d - e}. This determinant is positive when e is inside for a positively
     * oriented tetrahedron: when e is the centre of the circumsphere the four lifts are all equal to the squared
     * radius {@code r2}, so the determinant is {@code r2} times the determinant of the rows
     * {@code (px, py, pz, 1)}, which (subtracting the last row from the others and expanding along the last
     * column) equals {@link #orient3D} and is therefore positive. The sign cannot change while e moves inside
     * the sphere because the determinant only vanishes on the sphere.
     *
     * @param ax X coordinate of a.
     * @param ay Y coordinate of a.
     * @param az Z coordinate of a.
     * @param bx X coordinate of b.
     * @param by Y coordinate of b.
     * @param bz Z coordinate of b.
     * @param cx X coordinate of c.
     * @param cy Y coordinate of c.
     * @param cz Z coordinate of c.
     * @param dx X coordinate of d.
     * @param dy Y coordinate of d.
     * @param dz Z coordinate of d.
     * @param ex X coordinate of e.
     * @param ey Y coordinate of e.
     * @param ez Z coordinate of e.
     * @return in-sphere determinant.
     */
    static double inSphere(final double ax, final double ay, final double az,
                           final double bx, final double by, final double bz,
                           final double cx, final double cy, final double cz,
                           final double dx, final double dy, final double dz,
                           final double ex, final double ey, final double ez) {
        final var aex = ax - ex;
        final var aey = ay - ey;
        final var aez = az - ez;
        final var bex = bx - ex;
        final var bey = by - ey;
        final var bez = bz - ez;
        final var cex = cx - ex;
        final var cey = cy - ey;
        final var cez = cz - ez;
        final var dex = dx - ex;
        final var dey = dy - ey;
        final var dez = dz - ez;

        final var ab = aex * bey - bex * aey;
        final var bc = bex * cey - cex * bey;
        final var cd = cex * dey - dex * cey;
        final var da = dex * aey - aex * dey;
        final var ac = aex * cey - cex * aey;
        final var bd = bex * dey - dex * bey;

        final var abc = aez * bc - bez * ac + cez * ab;
        final var bcd = bez * cd - cez * bd + dez * bc;
        final var cda = cez * da + dez * ac + aez * cd;
        final var dab = dez * ab + aez * bd + bez * da;

        final var alift = aex * aex + aey * aey + aez * aez;
        final var blift = bex * bex + bey * bey + bez * bez;
        final var clift = cex * cex + cey * cey + cez * cez;
        final var dlift = dex * dex + dey * dey + dez * dez;

        return dlift * abc - clift * dab + blift * cda - alift * bcd;
    }

    /**
     * Builds the key of an undirected edge.
     *
     * @param i first vertex.
     * @param j second vertex.
     * @return key.
     */
    private static long key(final int i, final int j) {
        final var lo = Math.min(i, j);
        final var hi = Math.max(i, j);
        return ((long) lo << 32) | (hi & 0xffffffffL);
    }

    /**
     * Sets the coordinates of a super-tetrahedron vertex.
     *
     * @param i index.
     * @param x X coordinate.
     * @param y Y coordinate.
     * @param z Z coordinate.
     */
    private void setSuperVertex(final int i, final double x, final double y, final double z) {
        xs[i] = x;
        ys[i] = y;
        zs[i] = z;
    }

    /**
     * Loads into the scratch arrays the coordinates of a tetrahedron, replacing one of its vertices by a point.
     *
     * @param t       tetrahedron id.
     * @param replace position of the vertex to replace (-1 to replace none).
     * @param px      X coordinate of replacement.
     * @param py      Y coordinate of replacement.
     * @param pz      Z coordinate of replacement.
     */
    private void load(final int t, final int replace, final double px, final double py, final double pz) {
        for (var i = 0; i < N; i++) {
            if (i == replace) {
                cx[i] = px;
                cy[i] = py;
                cz[i] = pz;
            } else {
                final var v = vertices[N * t + i];
                cx[i] = xs[v];
                cy[i] = ys[v];
                cz[i] = zs[v];
            }
        }
    }

    /**
     * Orientation of a tetrahedron after replacing one of its vertices by a point. Positive when the point lies
     * on the same side of the opposite face as the replaced vertex.
     *
     * @param t       tetrahedron id.
     * @param replace position of the vertex to replace.
     * @param px      X coordinate of the point.
     * @param py      Y coordinate of the point.
     * @param pz      Z coordinate of the point.
     * @return orientation determinant.
     */
    private double orientReplaced(final int t, final int replace, final double px, final double py,
                                  final double pz) {
        load(t, replace, px, py, pz);
        return orient3D(cx[0], cy[0], cz[0], cx[1], cy[1], cz[1], cx[2], cy[2], cz[2], cx[3], cy[3], cz[3]);
    }

    /**
     * In-sphere test of a point against the circumsphere of a stored tetrahedron.
     *
     * @param t  tetrahedron id.
     * @param px X coordinate of the point.
     * @param py Y coordinate of the point.
     * @param pz Z coordinate of the point.
     * @return in-sphere determinant (positive when inside).
     */
    private double inSphereOf(final int t, final double px, final double py, final double pz) {
        load(t, -1, px, py, pz);
        return inSphere(cx[0], cy[0], cz[0], cx[1], cy[1], cz[1], cx[2], cy[2], cz[2], cx[3], cy[3], cz[3],
                px, py, pz);
    }

    /**
     * Finds an alive tetrahedron containing a point (possibly on its boundary) with a visibility walk starting
     * at the last created tetrahedron. Returns -1 if none is found.
     *
     * @param px X coordinate.
     * @param py Y coordinate.
     * @param pz Z coordinate.
     * @return tetrahedron id or -1.
     */
    private int locate(final double px, final double py, final double pz) {
        var t = last;
        final var limit = ntree + N;
        for (var step = 0; step < limit; step++) {
            var next = -1;
            var outside = false;
            final var offset = random.nextInt(N);
            for (var k = 0; k < N; k++) {
                final var i = (k + offset) % N;
                if (orientReplaced(t, i, px, py, pz) < 0.0) {
                    outside = true;
                    next = neighbours[N * t + i];
                    break;
                }
            }
            if (!outside) {
                return t;
            }
            if (next < 0) {
                return -1;
            }
            t = next;
        }

        // walk did not converge (degenerate cycling): exhaustive search
        for (var s = 0; s < ntree; s++) {
            if (status[s] <= 0) {
                continue;
            }
            var inside = true;
            for (var i = 0; i < N && inside; i++) {
                inside = orientReplaced(s, i, px, py, pz) >= 0.0;
            }
            if (inside) {
                return s;
            }
        }
        return -1;
    }

    /**
     * Inserts a point into the tetrahedralization.
     *
     * @param r point index.
     * @throws TriangulatorException if the point is degenerate even after fuzzing.
     */
    private void insertPoint(final int r) throws TriangulatorException {
        for (var attempt = 0; attempt < FUZZ_ATTEMPTS; attempt++) {
            if (tryInsert(r)) {
                return;
            }
            xs[r] += FUZZ * delx * (random.nextDouble() - 0.5);
            ys[r] += FUZZ * dely * (random.nextDouble() - 0.5);
            zs[r] += FUZZ * delz * (random.nextDouble() - 0.5);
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
        final var px = xs[r];
        final var py = ys[r];
        final var pz = zs[r];
        final var start = locate(px, py, pz);
        if (start < 0 || inSphereOf(start, px, py, pz) <= 0.0) {
            return false;
        }

        final var ncavity = collectCavity(start, px, py, pz);
        final var nboundary = collectBoundary(ncavity, px, py, pz);
        if (nboundary < 0) {
            return false;
        }
        fillCavity(r, ncavity, nboundary);
        return true;
    }

    /**
     * Collects with a breadth first search over face adjacency the tetrahedra whose circumsphere strictly
     * contains the point.
     *
     * @param start tetrahedron containing the point.
     * @param px    X coordinate.
     * @param py    Y coordinate.
     * @param pz    Z coordinate.
     * @return number of tetrahedra in {@link #cavity}.
     */
    private int collectCavity(final int start, final double px, final double py, final double pz) {
        stamp += 2;
        var ncavity = 0;
        cavity = ensureCapacity(cavity, 1);
        cavity[ncavity++] = start;
        marks[start] = stamp;
        var head = 0;
        while (head < ncavity) {
            final var t = cavity[head++];
            for (var i = 0; i < N; i++) {
                final var n = neighbours[N * t + i];
                if (n < 0 || marks[n] >= stamp) {
                    continue;
                }
                if (inSphereOf(n, px, py, pz) > 0.0) {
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
     * Collects the faces of the cavity boundary and checks that the cavity is star-shaped with respect to the
     * point.
     *
     * @param ncavity number of tetrahedra in the cavity.
     * @param px      X coordinate.
     * @param py      Y coordinate.
     * @param pz      Z coordinate.
     * @return number of boundary faces, or -1 if the point sees some boundary face from its wrong side or
     * coplanar (degenerate).
     */
    private int collectBoundary(final int ncavity, final double px, final double py, final double pz) {
        var nboundary = 0;
        for (var c = 0; c < ncavity; c++) {
            final var t = cavity[c];
            for (var i = 0; i < N; i++) {
                final var n = neighbours[N * t + i];
                if (n >= 0 && marks[n] == stamp) {
                    continue;
                }
                if (orientReplaced(t, i, px, py, pz) <= 0.0) {
                    return -1;
                }
                nboundary++;
            }
        }

        ensureBoundaryCapacity(nboundary);
        var b = 0;
        for (var c = 0; c < ncavity; c++) {
            final var t = cavity[c];
            for (var i = 0; i < N; i++) {
                final var n = neighbours[N * t + i];
                if (n >= 0 && marks[n] == stamp) {
                    continue;
                }
                boundaryFace[b] = i;
                boundaryOutside[b] = n;
                var outsideFace = -1;
                if (n >= 0) {
                    for (var k = 0; k < N; k++) {
                        if (neighbours[N * n + k] == t) {
                            outsideFace = k;
                            break;
                        }
                    }
                }
                boundaryOutsideFace[b] = outsideFace;
                for (var k = 0; k < N; k++) {
                    boundaryVertices[N * b + k] = vertices[N * t + k];
                }
                b++;
            }
        }
        return nboundary;
    }

    /**
     * Replaces the cavity by the tetrahedra connecting the new point to each boundary face, and links them.
     *
     * @param r         new point index.
     * @param ncavity   number of tetrahedra in the cavity.
     * @param nboundary number of boundary faces.
     */
    private void fillCavity(final int r, final int ncavity, final int nboundary) {
        for (var c = 0; c < ncavity; c++) {
            status[cavity[c]] = 0;
        }

        pendingEdges.clear();
        for (var b = 0; b < nboundary; b++) {
            final var face = boundaryFace[b];
            boundaryVertices[N * b + face] = r;

            final int t;
            if (b < ncavity) {
                t = cavity[b];
            } else {
                ensureTetrahedronCapacity();
                t = ntree++;
            }
            for (var k = 0; k < N; k++) {
                vertices[N * t + k] = boundaryVertices[N * b + k];
            }
            status[t] = 1;
            last = t;

            // face opposite to the new point is shared with the tetrahedron outside the cavity
            final var out = boundaryOutside[b];
            neighbours[N * t + face] = out;
            if (out >= 0) {
                neighbours[N * out + boundaryOutsideFace[b]] = t;
            }

            // remaining faces contain the new point and are shared with sibling new tetrahedra
            for (var k = 0; k < N; k++) {
                if (k == face) {
                    continue;
                }
                neighbours[N * t + k] = -1;
                // edge of the cavity boundary face opposite to vertex k: the two remaining non-new vertices
                var e0 = -1;
                var e1 = -1;
                for (var m = 0; m < N; m++) {
                    if (m == face || m == k) {
                        continue;
                    }
                    if (e0 < 0) {
                        e0 = vertices[N * t + m];
                    } else {
                        e1 = vertices[N * t + m];
                    }
                }
                final var edgeKey = key(e0, e1);
                final var other = pendingEdges.remove(edgeKey);
                if (other == null) {
                    pendingEdges.put(edgeKey, N * t + k);
                } else {
                    neighbours[N * t + k] = other / N;
                    neighbours[other] = t;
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
     * @param size required number of faces.
     */
    private void ensureBoundaryCapacity(final int size) {
        boundaryVertices = ensureCapacity(boundaryVertices, N * size);
        boundaryOutside = ensureCapacity(boundaryOutside, size);
        boundaryOutsideFace = ensureCapacity(boundaryOutsideFace, size);
        boundaryFace = ensureCapacity(boundaryFace, size);
    }

    /**
     * Ensures there is room to store one more tetrahedron.
     */
    private void ensureTetrahedronCapacity() {
        if (ntree == status.length) {
            final var capacity = status.length * 2;
            status = Arrays.copyOf(status, capacity);
            marks = Arrays.copyOf(marks, capacity);
            vertices = Arrays.copyOf(vertices, N * capacity);
            neighbours = Arrays.copyOf(neighbours, N * capacity);
        }
    }

    /**
     * Stores a new alive tetrahedron.
     *
     * @param a first vertex.
     * @param b second vertex.
     * @param c third vertex.
     * @param d fourth vertex.
     */
    private void storeTetrahedron(final int a, final int b, final int c, final int d) {
        ensureTetrahedronCapacity();
        final var t = ntree;
        vertices[N * t] = a;
        vertices[N * t + 1] = b;
        vertices[N * t + 2] = c;
        vertices[N * t + 3] = d;
        status[t] = 1;
        ntree++;
    }
}
