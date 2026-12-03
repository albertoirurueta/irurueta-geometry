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

import java.util.ArrayList;
import java.util.List;

/**
 * Triangulator of 2D point sets using a Delaunay triangulation.
 * <p>
 * The implementation is a port of the algorithm described in the Delaunay triangulation section of Numerical
 * Recipes 3rd edition (Press et al., 2007, {@code delaunay.h}): a super-triangle, random order insertion,
 * a triangle tree with daughters and edge flips using an in-circle test, with fuzzing of degenerate points.
 * <p>
 * Semantics:
 * <ul>
 *     <li>The {@link #triangulate(List)} and {@link #triangulate(List, List)} overloads always treat the list as
 *     an unordered point set. The result is the Delaunay triangulation of the convex hull of the points (triangles
 *     are counter-clockwise and satisfy the empty circumcircle property).</li>
 *     <li>{@link #triangulate(Polygon2D)} first checks whether the polygon is convex. A convex polygon is
 *     triangulated with the pure algorithm (the convex hull is the polygon itself, so its boundary is preserved).
 *     A non-convex polygon cannot be triangulated by a pure Delaunay triangulation without altering its
 *     boundary, so it is triangulated using a boundary preserving algorithm.</li>
 * </ul>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 */
public class DelaunayTriangulator2D extends Triangulator2D {

    /**
     * Relative tolerance used to detect colinear points and convex corners.
     */
    private static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.DELAUNAY_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles.
     * Convex polygons are triangulated using the pure Delaunay algorithm, non-convex polygons use a boundary
     * preserving algorithm.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon) throws TriangulatorException {
        final var vertices = polygon.getVertices();
        if (isConvex(vertices)) {
            return triangulate(vertices, null);
        }
        return new ConstrainedDelaunayTriangulator2D().triangulate(vertices, null);
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull.
     *
     * @param vertices List of points.
     * @return List of triangles.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               points, colinear or coincident points, or non-finite points).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a set of points. The result is the Delaunay triangulation of their convex hull.
     *
     * @param vertices List of points.
     * @param indices  List where indices of original points of each triangle will be stored (cleared first),
     *                 counter-clockwise. If null, indices won't be stored.
     * @return List of triangles. Triangles use the original point instances.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               points, colinear or coincident points, or non-finite points).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        final var x = new double[n];
        final var y = new double[n];
        for (var i = 0; i < n; i++) {
            final var point = vertices.get(i);
            if (point.isAtInfinity()) {
                throw new TriangulatorException("point at infinity");
            }
            x[i] = point.getInhomX();
            y[i] = point.getInhomY();
            if (!Double.isFinite(x[i]) || !Double.isFinite(y[i])) {
                throw new TriangulatorException("non finite point");
            }
        }
        if (areColinear(x, y)) {
            throw new TriangulatorException("colinear or coincident points");
        }

        final var engine = new DelaunayEngine(x, y);

        final var result = new ArrayList<Triangle2D>();
        if (indices != null) {
            indices.clear();
        }
        final var size = engine.getTreeSize();
        for (var t = 0; t < size; t++) {
            if (!engine.isResultTriangle(t)) {
                continue;
            }
            final var a = engine.getVertex(t, 0);
            final var b = engine.getVertex(t, 1);
            final var c = engine.getVertex(t, 2);
            result.add(new Triangle2D(vertices.get(a), vertices.get(b), vertices.get(c)));
            if (indices != null) {
                indices.add(new int[]{a, b, c});
            }
        }
        return result;
    }

    /**
     * Checks whether a polygon is strictly convex: all corners turn to the same side (using a relative
     * tolerance, so colinear consecutive vertices are not convex) and the boundary winds once around its
     * interior.
     *
     * @param vertices ordered polygon vertices.
     * @return true if the polygon is convex, false otherwise.
     */
    static boolean isConvex(final List<Point2D> vertices) {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            return false;
        }

        var sign = 0;
        var totalAngle = 0.0;
        for (var i = 0; i < n; i++) {
            final var p0 = vertices.get(i);
            final var p1 = vertices.get((i + 1) % n);
            final var p2 = vertices.get((i + 2) % n);
            final var e1x = p1.getInhomX() - p0.getInhomX();
            final var e1y = p1.getInhomY() - p0.getInhomY();
            final var e2x = p2.getInhomX() - p1.getInhomX();
            final var e2y = p2.getInhomY() - p1.getInhomY();
            final var cross = e1x * e2y - e1y * e2x;
            final var dot = e1x * e2x + e1y * e2y;
            final var norm = Math.hypot(e1x, e1y) * Math.hypot(e2x, e2y);
            if (Double.isNaN(cross) || Math.abs(cross) <= RELATIVE_TOLERANCE * norm) {
                return false;
            }
            final var currentSign = cross > 0.0 ? 1 : -1;
            if (sign == 0) {
                sign = currentSign;
            } else if (sign != currentSign) {
                return false;
            }
            totalAngle += Math.atan2(cross, dot);
        }
        // a convex polygon turns exactly once (2 * PI), star shaped polygons turn more
        return Math.abs(Math.abs(totalAngle) - 2.0 * Math.PI) < 1e-6;
    }

    /**
     * Checks whether all points are colinear (or coincident) using a relative tolerance.
     *
     * @param x X coordinates.
     * @param y Y coordinates.
     * @return true if colinear.
     */
    private static boolean areColinear(final double[] x, final double[] y) {
        final var n = x.length;
        var far = 0;
        var maxDist = 0.0;
        for (var i = 1; i < n; i++) {
            final var dist = Math.hypot(x[i] - x[0], y[i] - y[0]);
            if (dist > maxDist) {
                maxDist = dist;
                far = i;
            }
        }
        if (maxDist == 0.0) {
            return true;
        }
        final var dx = x[far] - x[0];
        final var dy = y[far] - y[0];
        var maxCross = 0.0;
        for (var i = 1; i < n; i++) {
            maxCross = Math.max(maxCross, Math.abs(dx * (y[i] - y[0]) - dy * (x[i] - x[0])));
        }
        return maxCross <= RELATIVE_TOLERANCE * maxDist * maxDist;
    }
}
