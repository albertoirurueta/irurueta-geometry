/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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
 * Package-private engine implementing the incremental Delaunay triangulation of a 2D point set.
 * It is a port of the {@code Delaunay} structure of delaunay.h, Numerical Recipes 3rd edition
 * (Press et al., 2007): a super-triangle encloses all the points, points are inserted in pseudo-random order
 * into a triangle tree (each replaced triangle keeps its daughters, so containing triangles are located by
 * descending the tree), and edges are flipped using an in-circle test. Points lying on an edge of an existing
 * triangle (degenerate) are slightly displaced ("fuzzed") up to {@link #FUZZ_ATTEMPTS} times.
 * <p>
 * Differences with the original: the triangle tree grows dynamically instead of using a fixed size, the edge
 * hash is a {@link HashMap} keyed by directed edges, the pseudo-random generator is a fixed-seed
 * {@link SplittableRandom} (results are deterministic), and the in-circle test uses the 4x4 determinant form
 * translated to the queried point instead of the circumcircle radius form, because it does not fail for
 * colinear triangles and is cheaper in the inner loop.
 * <p>
 * As in the original, the super-triangle is finite, so thin triangles along the convex hull (whose circumcircle
 * encloses a super-triangle vertex) may be missing from the result; for thin inputs the super-triangle is thin too,
 * because it scales with the width and height of the bounding box separately. {@link DelaunayTriangulator2D}
 * restores them, or rebuilds the triangulation with a sweep when the result does not cover the convex hull.
 * <p>
 * Instances are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class DelaunayEngine {

    /**
     * Relative displacement used to fuzz degenerate points.
     */
    static final double FUZZ = 1.0e-6;

    /**
     * Scale of the super-triangle relative to the bounding box of the points.
     */
    static final double BIG_SCALE = 1000.0;

    /**
     * Number of attempts to insert a degenerate point before failing.
     */
    static final int FUZZ_ATTEMPTS = 3;

    /**
     * Fixed seed so that results are deterministic.
     */
    private static final long SEED = 14921620L;

    /**
     * Initial capacity of triangle arrays.
     */
    private static final int INITIAL_CAPACITY = 64;

    /**
     * Number of points (excluding the 3 super-triangle vertices).
     */
    private final int npts;

    /**
     * X coordinates of points followed by the 3 super-triangle vertices.
     */
    private final double[] xs;

    /**
     * Y coordinates of points followed by the 3 super-triangle vertices.
     */
    private final double[] ys;

    /**
     * Width of the bounding box.
     */
    private final double delx;

    /**
     * Height of the bounding box.
     */
    private final double dely;

    /**
     * Vertex ids of each triangle (3 per triangle, counter-clockwise).
     */
    private int[] vertices = new int[3 * INITIAL_CAPACITY];

    /**
     * Daughter triangle ids of each triangle (3 per triangle, -1 when none).
     */
    private int[] daughters = new int[3 * INITIAL_CAPACITY];

    /**
     * Status of each triangle: 1 alive, 0 replaced, -1 discarded.
     */
    private int[] status = new int[INITIAL_CAPACITY];

    /**
     * Number of stored triangles (tree size).
     */
    private int ntree;

    /**
     * Maps directed edges to the alive triangle that contains them.
     */
    private final Map<Long, Integer> edges = new HashMap<>();

    /**
     * Pseudo-random generator.
     */
    private final SplittableRandom random = new SplittableRandom(SEED);

    /**
     * Task stack used to flip edges.
     */
    private int[] tasks = new int[3 * 64];

    /**
     * Constructor. Computes the triangulation.
     *
     * @param x X coordinates of points.
     * @param y Y coordinates of points.
     * @throws TriangulatorException if points are degenerate even after fuzzing.
     */
    DelaunayEngine(final double[] x, final double[] y) throws TriangulatorException {
        npts = x.length;
        xs = Arrays.copyOf(x, npts + 3);
        ys = Arrays.copyOf(y, npts + 3);
        var xl = x[0];
        var xh = x[0];
        var yl = y[0];
        var yh = y[0];
        for (var j = 1; j < npts; j++) {
            xl = Math.min(xl, x[j]);
            xh = Math.max(xh, x[j]);
            yl = Math.min(yl, y[j]);
            yh = Math.max(yh, y[j]);
        }
        delx = xh - xl;
        dely = yh - yl;
        xs[npts] = 0.5 * (xl + xh);
        ys[npts] = yh + BIG_SCALE * dely;
        xs[npts + 1] = xl - 0.5 * BIG_SCALE * delx;
        ys[npts + 1] = yl - 0.5 * BIG_SCALE * dely;
        xs[npts + 2] = xh + 0.5 * BIG_SCALE * delx;
        ys[npts + 2] = yl - 0.5 * BIG_SCALE * dely;
        storeTriangle(npts, npts + 1, npts + 2);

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
     * Gets number of triangles stored in the tree (alive or not).
     *
     * @return number of stored triangles.
     */
    int getTreeSize() {
        return ntree;
    }

    /**
     * Indicates whether a stored triangle is alive and only uses input points (not super-triangle vertices).
     *
     * @param t triangle id.
     * @return true if it belongs to the final triangulation.
     */
    boolean isResultTriangle(final int t) {
        return status[t] > 0 && vertices[3 * t] < npts && vertices[3 * t + 1] < npts && vertices[3 * t + 2] < npts;
    }

    /**
     * Gets a vertex id of a triangle.
     *
     * @param t triangle id.
     * @param i vertex position (0 to 2).
     * @return point index.
     */
    int getVertex(final int t, final int i) {
        return vertices[3 * t + i];
    }

    /**
     * Determinant based in-circle predicate. Returns a positive value when point d lies strictly inside the
     * circumcircle of the counter-clockwise triangle (a, b, c), negative when outside and zero when on it.
     * Coordinates are translated to d to reduce cancellation.
     *
     * @param ax X coordinate of a.
     * @param ay Y coordinate of a.
     * @param bx X coordinate of b.
     * @param by Y coordinate of b.
     * @param cx X coordinate of c.
     * @param cy Y coordinate of c.
     * @param dx X coordinate of d.
     * @param dy Y coordinate of d.
     * @return in-circle determinant.
     */
    static double inCircle(final double ax, final double ay, final double bx, final double by,
                           final double cx, final double cy, final double dx, final double dy) {
        final var adx = ax - dx;
        final var ady = ay - dy;
        final var bdx = bx - dx;
        final var bdy = by - dy;
        final var cdx = cx - dx;
        final var cdy = cy - dy;
        final var ad = adx * adx + ady * ady;
        final var bd = bdx * bdx + bdy * bdy;
        final var cd = cdx * cdx + cdy * cdy;
        return adx * (bdy * cd - bd * cdy) - ady * (bdx * cd - bd * cdx) + ad * (bdx * cdy - bdy * cdx);
    }

    /**
     * Builds the key of a directed edge.
     *
     * @param i start vertex.
     * @param j end vertex.
     * @return key.
     */
    private static long key(final int i, final int j) {
        return ((long) i << 32) | (j & 0xffffffffL);
    }

    /**
     * Finds the alive triangle containing the point. Returns -1 if none.
     *
     * @param px X coordinate.
     * @param py Y coordinate.
     * @return triangle id or -1.
     */
    private int whichContainsPoint(final double px, final double py) {
        var k = 0;
        while (status[k] <= 0) {
            var found = -1;
            for (var i = 0; i < 3; i++) {
                final var j = daughters[3 * k + i];
                if (j >= 0 && contains(j, px, py) > 0) {
                    found = j;
                    break;
                }
            }
            if (found < 0) {
                return -1;
            }
            k = found;
        }
        return k;
    }

    /**
     * Strict containment test.
     *
     * @param t  triangle id.
     * @param px X coordinate.
     * @param py Y coordinate.
     * @return 1 if strictly inside, 0 if on boundary, -1 if outside.
     */
    private int contains(final int t, final double px, final double py) {
        var zero = false;
        for (var i = 0; i < 3; i++) {
            final var a = vertices[3 * t + i];
            final var b = vertices[3 * t + (i + 1) % 3];
            final var d = (xs[b] - xs[a]) * (py - ys[a]) - (ys[b] - ys[a]) * (px - xs[a]);
            if (d < 0.0) {
                return -1;
            }
            if (d == 0.0) {
                zero = true;
            }
        }
        return zero ? 0 : 1;
    }

    /**
     * Inserts a point into the triangulation.
     *
     * @param r point index.
     * @throws TriangulatorException if the point is degenerate even after fuzzing.
     */
    private void insertPoint(final int r) throws TriangulatorException {
        var tno = -1;
        for (var attempt = 0; attempt < FUZZ_ATTEMPTS; attempt++) {
            tno = whichContainsPoint(xs[r], ys[r]);
            if (tno >= 0) {
                break;
            }
            xs[r] += FUZZ * delx * (random.nextDouble() - 0.5);
            ys[r] += FUZZ * dely * (random.nextDouble() - 0.5);
        }
        if (tno < 0) {
            throw new TriangulatorException("points degenerate even after fuzzing");
        }

        final var i = vertices[3 * tno];
        final var j = vertices[3 * tno + 1];
        final var k = vertices[3 * tno + 2];
        storeTriangle(r, i, j);
        var ntask = push(0, r, i, j);
        storeTriangle(r, j, k);
        ntask = push(ntask, r, j, k);
        storeTriangle(r, k, i);
        ntask = push(ntask, r, k, i);
        eraseTriangle(tno, ntree - 3, ntree - 2, ntree - 1);

        while (ntask > 0) {
            ntask -= 3;
            final var s = tasks[ntask];
            final var ti = tasks[ntask + 1];
            final var tj = tasks[ntask + 2];
            final var neighbor = edges.get(key(tj, ti));
            final var current = edges.get(key(ti, tj));
            if (neighbor == null || current == null || status[neighbor] <= 0 || status[current] <= 0
                    || oppositeVertex(current, ti, tj) != s) {
                continue;
            }
            final var l = oppositeVertex(neighbor, tj, ti);
            if (inCircle(xs[tj], ys[tj], xs[s], ys[s], xs[ti], ys[ti], xs[l], ys[l]) > 0.0) {
                storeTriangle(s, l, tj);
                final var d0 = ntree - 1;
                storeTriangle(s, ti, l);
                final var d1 = ntree - 1;
                eraseTriangle(current, d0, d1, -1);
                eraseTriangle(neighbor, d0, d1, -1);
                edges.remove(key(ti, tj));
                edges.remove(key(tj, ti));
                ntask = push(ntask, s, l, tj);
                ntask = push(ntask, s, ti, l);
            }
        }
    }

    /**
     * Pushes a task into the stack.
     *
     * @param ntask current stack top.
     * @param s     apex vertex.
     * @param i     edge start.
     * @param j     edge end.
     * @return new stack top.
     */
    private int push(final int ntask, final int s, final int i, final int j) {
        if (ntask + 3 > tasks.length) {
            tasks = Arrays.copyOf(tasks, tasks.length * 2);
        }
        tasks[ntask] = s;
        tasks[ntask + 1] = i;
        tasks[ntask + 2] = j;
        return ntask + 3;
    }

    /**
     * Gets the vertex of a triangle that is not part of the directed edge (a, b).
     *
     * @param t triangle id.
     * @param a edge start.
     * @param b edge end.
     * @return opposite vertex.
     */
    private int oppositeVertex(final int t, final int a, final int b) {
        for (var i = 0; i < 3; i++) {
            final var v = vertices[3 * t + i];
            if (v != a && v != b) {
                return v;
            }
        }
        return -1;
    }

    /**
     * Marks a triangle as replaced by its daughters.
     *
     * @param t  triangle id.
     * @param d0 first daughter.
     * @param d1 second daughter.
     * @param d2 third daughter.
     */
    private void eraseTriangle(final int t, final int d0, final int d1, final int d2) {
        daughters[3 * t] = d0;
        daughters[3 * t + 1] = d1;
        daughters[3 * t + 2] = d2;
        status[t] = 0;
    }

    /**
     * Stores a new alive triangle and registers its directed edges.
     *
     * @param a first vertex.
     * @param b second vertex.
     * @param c third vertex.
     */
    private void storeTriangle(final int a, final int b, final int c) {
        if (ntree == status.length) {
            final var capacity = status.length * 2;
            status = Arrays.copyOf(status, capacity);
            vertices = Arrays.copyOf(vertices, 3 * capacity);
            daughters = Arrays.copyOf(daughters, 3 * capacity);
        }
        final var t = ntree;
        vertices[3 * t] = a;
        vertices[3 * t + 1] = b;
        vertices[3 * t + 2] = c;
        daughters[3 * t] = -1;
        daughters[3 * t + 1] = -1;
        daughters[3 * t + 2] = -1;
        status[t] = 1;
        edges.put(key(a, b), t);
        edges.put(key(b, c), t);
        edges.put(key(c, a), t);
        ntree++;
    }
}
