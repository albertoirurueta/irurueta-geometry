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

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;

/**
 * Computes the Delaunay tetrahedralization of a set of distinct 3D points by gift wrapping, using exact predicates.
 * <p>
 * {@link DelaunayEngine3D} cannot be used for nearly coplanar points: it needs a finite super-tetrahedron, and
 * the circumsphere of every nearly flat tetrahedron is so large that it contains the vertices of the
 * super-tetrahedron, so all of the tetrahedra can be lost. This class needs no super-tetrahedron: it finds a single
 * Delaunay tetrahedron (the seed) and grows from it, completing each boundary face with the point whose circumsphere
 * with the face contains no other point (gift wrapping), until every boundary face is on the convex hull.
 * <p>
 * Orientations and in-sphere tests are exact ({@link RobustPredicates}), so thin tetrahedra do not fail. Cospherical
 * points have several valid tetrahedralizations; a consistent rule is needed to choose one of them, otherwise
 * neighbouring tetrahedra may overlap and the wrapping does not end. That rule is a symbolic perturbation that
 * raises the lift of the point with the lowest index first, so that all the decisions refer to the same perturbed
 * (and hence non-degenerate) point set.
 * <p>
 * The cost is the number of tetrahedra times the number of points, so it is only meant as a fallback for the cases
 * the engine cannot solve. As every test runs on all the points, the signs that plain {@code double} arithmetic can
 * certify are obtained without calling {@link RobustPredicates}, whose own filter is valid for any number of
 * dimensions, but is much slower and certifies fewer signs because it works with the raw coordinates instead of their
 * differences.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * Bibliography:
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-bowyer">bib-bowyer</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-watson">bib-watson</a>,
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-shewchuk">bib-shewchuk</a>.
 * </p>
 */
final class DelaunayGiftWrapper3D {

    /**
     * Number of coordinates of a point.
     */
    private static final int DIM = 3;

    /**
     * Number of vertices (and faces) of a tetrahedron.
     */
    private static final int N = 4;

    /**
     * Maximum number of tetrahedra per point before giving up.
     */
    private static final int MAX_STEPS_PER_POINT = 1000;

    /**
     * Unit roundoff of {@code double} arithmetic.
     */
    private static final double ROUNDOFF = 0x1p-53;

    /**
     * Error bound of the orientation determinant, relative to its permanent. Shewchuk (<i>Adaptive Precision
     * Floating-Point Arithmetic and Fast Robust Geometric Predicates</i>, 1997) proves slightly more than 7 times the
     * roundoff, which is doubled here for safety.
     */
    private static final double ORIENT_BOUND = 14.0 * ROUNDOFF;

    /**
     * Error bound of the in-sphere determinant, relative to its permanent. Shewchuk proves slightly more than 16
     * times the roundoff, which is doubled here for safety.
     */
    private static final double IN_SPHERE_BOUND = 32.0 * ROUNDOFF;

    /**
     * Smallest permanent accepted by the filters, as the error bounds are not valid if products underflow.
     */
    private static final double MIN_PERMANENT = 1e-200;

    /**
     * X coordinates of the points.
     */
    private final double[] x;

    /**
     * Y coordinates of the points.
     */
    private final double[] y;

    /**
     * Z coordinates of the points.
     */
    private final double[] z;

    /**
     * Buffer with the coordinates of four points, reused by the orientation test.
     */
    private final double[] orientBuffer = new double[N * DIM];

    /**
     * Buffer with the coordinates of the four vertices of a tetrahedron, reused by the in-sphere test.
     */
    private final double[] sphereBuffer = new double[N * DIM];

    /**
     * Buffer with the coordinates of the point tested by the in-sphere test.
     */
    private final double[] queryBuffer = new double[DIM];

    /**
     * Constructor.
     *
     * @param x X coordinates of the distinct points.
     * @param y Y coordinates of the distinct points.
     * @param z Z coordinates of the distinct points.
     */
    DelaunayGiftWrapper3D(final double[] x, final double[] y, final double[] z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    /**
     * Computes the Delaunay tetrahedralization of the points.
     *
     * @return positively oriented tetrahedra (indices of the points).
     * @throws TriangulatorException if the points do not enclose any volume (they are coplanar, colinear or there
     *                               are less than four), or the wrapping does not end.
     */
    List<int[]> tetrahedralize() throws TriangulatorException {
        final var tetrahedra = new ArrayList<int[]>();
        final var boundary = new HashMap<DelaunayTetrahedralizer3D.FaceKey, int[]>();
        final var pending = new ArrayDeque<DelaunayTetrahedralizer3D.FaceKey>();

        tetrahedra.add(seed());
        DelaunayTetrahedralizer3D.toggleFaces(tetrahedra.get(0), 0, boundary, pending);

        var steps = 0L;
        final var maxSteps = (long) MAX_STEPS_PER_POINT * x.length;
        while (!pending.isEmpty()) {
            final var key = pending.poll();
            final var owner = boundary.get(key);
            if (owner == null) {
                continue;
            }
            final var a = key.a();
            final var b = key.b();
            final var c = key.c();
            final var side = -orientSign(a, b, c, tetrahedra.get(owner[0])[owner[1]]);
            final var p = wrap(a, b, c, side);
            if (p < 0) {
                // convex hull face
                continue;
            }
            steps++;
            if (steps > maxSteps) {
                throw new TriangulatorException("tetrahedralization cannot be completed");
            }
            tetrahedra.add(create(a, b, c, p, side));
            DelaunayTetrahedralizer3D.toggleFaces(tetrahedra.get(tetrahedra.size() - 1), tetrahedra.size() - 1,
                    boundary, pending);
        }
        return tetrahedra;
    }

    /**
     * Creates a positively oriented tetrahedron.
     *
     * @param a    first vertex of the face.
     * @param b    second vertex of the face.
     * @param c    third vertex of the face.
     * @param d    fourth vertex.
     * @param side sign of the orientation of (a, b, c, d).
     * @return vertices of the tetrahedron.
     */
    private static int[] create(final int a, final int b, final int c, final int d, final int side) {
        return side > 0 ? new int[]{a, b, c, d} : new int[]{b, a, c, d};
    }

    /**
     * Finds a first Delaunay tetrahedron. The nearest point to point 0 forms with it an edge of the Delaunay
     * tetrahedralization (the sphere having that edge as diameter contains no other point). Third points are
     * tried by ascending circumradius, and the first tetrahedron whose circumsphere is empty is accepted.
     *
     * @return positively oriented tetrahedron.
     * @throws TriangulatorException if there is no such tetrahedron, that is, the points enclose no volume.
     */
    private int[] seed() throws TriangulatorException {
        final var n = x.length;
        if (n < DelaunayTetrahedralizer3D.MIN_POINTS) {
            throw new TriangulatorException("not enough points");
        }
        final var a = 0;
        var b = 1;
        for (var i = 2; i < n; i++) {
            if (squaredDistance(a, i) < squaredDistance(a, b)) {
                b = i;
            }
        }

        final var radii = new double[n];
        final var candidates = new ArrayList<Integer>(n);
        for (var i = 1; i < n; i++) {
            if (i != b) {
                radii[i] = circumradius(a, b, i);
                if (Double.isFinite(radii[i])) {
                    candidates.add(i);
                }
            }
        }
        candidates.sort(Comparator.comparingDouble(i -> radii[i]));

        for (final var c : candidates) {
            for (var side = 1; side >= -1; side -= 2) {
                final var d = wrap(a, b, c, side);
                if (d >= 0 && isEmptySphere(a, b, c, d, side)) {
                    return create(a, b, c, d, side);
                }
            }
        }
        throw new TriangulatorException("points do not enclose a volume");
    }

    /**
     * Checks whether the circumsphere of a tetrahedron contains no other point.
     *
     * @param a           first vertex.
     * @param b           second vertex.
     * @param c           third vertex.
     * @param d           fourth vertex.
     * @param orientation sign of the orientation of the tetrahedron.
     * @return true if no point is inside the circumsphere.
     */
    private boolean isEmptySphere(final int a, final int b, final int c, final int d, final int orientation) {
        for (var p = 0; p < x.length; p++) {
            if (p != a && p != b && p != c && p != d && isInside(a, b, c, d, orientation, p) > 0) {
                return false;
            }
        }
        return true;
    }

    /**
     * Finds the point on one side of a face whose circumsphere with the face contains none of the other points
     * on that side.
     *
     * @param a    first vertex of the face.
     * @param b    second vertex of the face.
     * @param c    third vertex of the face.
     * @param side sign of the orientation of (a, b, c, p) of the points to consider.
     * @return index of the point, or -1 if there are no points on that side (the face is on the convex hull).
     */
    private int wrap(final int a, final int b, final int c, final int side) {
        var best = -1;
        for (var p = 0; p < x.length; p++) {
            if (p != a && p != b && p != c && orientSign(a, b, c, p) == side
                    && (best < 0 || isInside(a, b, c, best, side, p) > 0)) {
                best = p;
            }
        }
        return best;
    }

    /**
     * Sign of the orientation of four points.
     *
     * @param a first point.
     * @param b second point.
     * @param c third point.
     * @param d fourth point.
     * @return positive if (a, b, c, d) is positively oriented, negative if negatively oriented, zero if coplanar.
     */
    private int orientSign(final int a, final int b, final int c, final int d) {
        final var adx = x[a] - x[d];
        final var ady = y[a] - y[d];
        final var adz = z[a] - z[d];
        final var bdx = x[b] - x[d];
        final var bdy = y[b] - y[d];
        final var bdz = z[b] - z[d];
        final var cdx = x[c] - x[d];
        final var cdy = y[c] - y[d];
        final var cdz = z[c] - z[d];
        final var determinant = adx * (bdy * cdz - bdz * cdy) + ady * (bdz * cdx - bdx * cdz)
                + adz * (bdx * cdy - bdy * cdx);
        final var permanent = Math.abs(adx) * (Math.abs(bdy * cdz) + Math.abs(bdz * cdy))
                + Math.abs(ady) * (Math.abs(bdz * cdx) + Math.abs(bdx * cdz))
                + Math.abs(adz) * (Math.abs(bdx * cdy) + Math.abs(bdy * cdx));
        if (isCertain(determinant, permanent, ORIENT_BOUND)) {
            return determinant > 0.0 ? 1 : -1;
        }

        fill(orientBuffer, a, b, c, d);
        return RobustPredicates.orientSign(orientBuffer, DIM);
    }

    /**
     * Sign telling whether a point is inside the circumsphere of a tetrahedron. Cospherical points are decided
     * with a symbolic perturbation that raises the lift of the point with the lowest index first: the five points
     * are visited by ascending index; the point itself is "outside"; for a vertex of the tetrahedron, the
     * orientation of the tetrahedron with that vertex replaced by the point decides (positive is "inside",
     * negative is "outside") and zero continues with the next index. The rule is the same for every tetrahedron,
     * so the result never depends on which tetrahedron asks.
     *
     * @param a           first vertex.
     * @param b           second vertex.
     * @param c           third vertex.
     * @param d           fourth vertex.
     * @param orientation sign of the orientation of (a, b, c, d).
     * @param p           point to test.
     * @return positive if inside, negative if outside. It is never zero.
     */
    private int isInside(final int a, final int b, final int c, final int d, final int orientation, final int p) {
        final var fast = filteredInSphereSign(a, b, c, d, p);
        if (fast != 0) {
            return orientation * fast;
        }

        fill(sphereBuffer, a, b, c, d);
        queryBuffer[0] = x[p];
        queryBuffer[1] = y[p];
        queryBuffer[2] = z[p];
        final var sign = orientation * RobustPredicates.inSphereSign(sphereBuffer, queryBuffer, DIM);
        if (sign != 0) {
            return sign;
        }

        final var vertices = new int[]{a, b, c, d};
        final var order = new int[]{0, 1, 2, 3};
        // visit the vertices by ascending index (insertion sort of four elements)
        for (var i = 1; i < N; i++) {
            for (var j = i; j > 0 && vertices[order[j]] < vertices[order[j - 1]]; j--) {
                final var tmp = order[j];
                order[j] = order[j - 1];
                order[j - 1] = tmp;
            }
        }
        for (final var position : order) {
            if (vertices[position] > p) {
                return -1;
            }
            final var original = vertices[position];
            vertices[position] = p;
            final var s = orientation * orientSign(vertices[0], vertices[1], vertices[2], vertices[3]);
            vertices[position] = original;
            if (s != 0) {
                return s;
            }
        }
        return -1;
    }

    /**
     * Sign of the in-sphere determinant if {@code double} arithmetic is enough to certify it.
     *
     * @param a first vertex.
     * @param b second vertex.
     * @param c third vertex.
     * @param d fourth vertex.
     * @param e point to test.
     * @return sign of {@link DelaunayEngine3D#inSphere}, or zero if it is not certain.
     */
    private int filteredInSphereSign(final int a, final int b, final int c, final int d, final int e) {
        final var determinant = DelaunayEngine3D.inSphere(x[a], y[a], z[a], x[b], y[b], z[b], x[c], y[c], z[c],
                x[d], y[d], z[d], x[e], y[e], z[e]);

        // permanent of the determinant: the same expansion with the absolute value of every term
        final var ax = Math.abs(x[a] - x[e]);
        final var ay = Math.abs(y[a] - y[e]);
        final var az = Math.abs(z[a] - z[e]);
        final var bx = Math.abs(x[b] - x[e]);
        final var by = Math.abs(y[b] - y[e]);
        final var bz = Math.abs(z[b] - z[e]);
        final var cx = Math.abs(x[c] - x[e]);
        final var cy = Math.abs(y[c] - y[e]);
        final var cz = Math.abs(z[c] - z[e]);
        final var dx = Math.abs(x[d] - x[e]);
        final var dy = Math.abs(y[d] - y[e]);
        final var dz = Math.abs(z[d] - z[e]);
        final var ab = ax * by + bx * ay;
        final var bc = bx * cy + cx * by;
        final var cd = cx * dy + dx * cy;
        final var da = dx * ay + ax * dy;
        final var ac = ax * cy + cx * ay;
        final var bd = bx * dy + dx * by;
        final var permanent = (dx * dx + dy * dy + dz * dz) * (az * bc + bz * ac + cz * ab)
                + (cx * cx + cy * cy + cz * cz) * (dz * ab + az * bd + bz * da)
                + (bx * bx + by * by + bz * bz) * (cz * da + dz * ac + az * cd)
                + (ax * ax + ay * ay + az * az) * (bz * cd + cz * bd + dz * bc);
        if (isCertain(determinant, permanent, IN_SPHERE_BOUND)) {
            return determinant > 0.0 ? 1 : -1;
        }
        return 0;
    }

    /**
     * Checks whether the sign of a determinant computed with {@code double} arithmetic is certain.
     *
     * @param determinant computed determinant.
     * @param permanent   sum of the absolute values of the terms of the determinant.
     * @param bound       error bound relative to the permanent.
     * @return true if the sign is certain, false otherwise (also if there has been any overflow or underflow).
     */
    private static boolean isCertain(final double determinant, final double permanent, final double bound) {
        return permanent > MIN_PERMANENT && permanent < Double.POSITIVE_INFINITY
                && Math.abs(determinant) > bound * permanent;
    }

    /**
     * Copies the coordinates of points into a buffer.
     *
     * @param buffer buffer to be filled.
     * @param points indices of the points.
     */
    private void fill(final double[] buffer, final int... points) {
        var k = 0;
        for (final var point : points) {
            buffer[k++] = x[point];
            buffer[k++] = y[point];
            buffer[k++] = z[point];
        }
    }

    /**
     * Computes the squared distance between two points.
     *
     * @param i first point.
     * @param j second point.
     * @return squared distance.
     */
    private double squaredDistance(final int i, final int j) {
        final var dx = x[i] - x[j];
        final var dy = y[i] - y[j];
        final var dz = z[i] - z[j];
        return dx * dx + dy * dy + dz * dz;
    }

    /**
     * Computes the squared circumradius of the triangle of three points.
     *
     * @param a first point.
     * @param b second point.
     * @param c third point.
     * @return squared circumradius, infinite or NaN for colinear points.
     */
    private double circumradius(final int a, final int b, final int c) {
        final var ux = x[b] - x[a];
        final var uy = y[b] - y[a];
        final var uz = z[b] - z[a];
        final var vx = x[c] - x[a];
        final var vy = y[c] - y[a];
        final var vz = z[c] - z[a];
        final var cx = uy * vz - uz * vy;
        final var cy = uz * vx - ux * vz;
        final var cz = ux * vy - uy * vx;
        return squaredDistance(a, b) * squaredDistance(b, c) * squaredDistance(a, c) / (cx * cx + cy * cy + cz * cz);
    }
}
