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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Triangulator for 2D polygons that automatically picks the most suitable method for each polygon.
 * Vertices are always treated as an ordered polygon (so the boundary is preserved), applying these rules:
 * <ul>
 *     <li>3 vertices: the triangle itself is returned (indices {@code {0, 1, 2}}), unless it is degenerate
 *     (zero area or non-finite coordinates), in which case a {@link TriangulatorException} is raised.</li>
 *     <li>4 vertices: the quadrilateral is split along the valid diagonal that maximises the smallest interior
 *     angle of the two resulting triangles (for a concave quadrilateral the only valid diagonal is the one
 *     through the reflex vertex).</li>
 *     <li>Convex polygons with more vertices: {@link DelaunayTriangulator2D}.</li>
 *     <li>Any other polygon: {@link ConstrainedDelaunayTriangulator2D}.</li>
 *     <li>If any of the previous methods fails, {@link VanGoghTriangulator2D} is used as a fallback (clockwise
 *     polygons are passed to it in reversed order, since ear clipping requires counterclockwise vertices).</li>
 * </ul>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-automatic.html">Triangulation: automatic method</a>.
 */
public class AutomaticTriangulator2D extends Triangulator2D {

    /**
     * Number of vertices of a quadrilateral.
     */
    private static final int QUAD_VERTICES = 4;

    /**
     * Triangulator used for convex polygons.
     */
    private final DelaunayTriangulator2D delaunayTriangulator = new DelaunayTriangulator2D();

    /**
     * Triangulator used for non-convex polygons.
     */
    private final ConstrainedDelaunayTriangulator2D constrainedTriangulator =
            new ConstrainedDelaunayTriangulator2D();

    /**
     * Triangulator used as a fallback when any other method fails.
     */
    private final VanGoghTriangulator2D vanGoghTriangulator = new VanGoghTriangulator2D();

    /**
     * Constructor.
     */
    public AutomaticTriangulator2D() {
        // no action needed
    }

    /**
     * Returns triangulator method.
     *
     * @return {@link TriangulatorMethod#AUTOMATIC_TRIANGULATOR}.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.AUTOMATIC_TRIANGULATOR;
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon) throws TriangulatorException {
        return triangulate(polygon, null);
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles, also providing the indices of the
     * vertices of each triangle.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original polygon vertices will be stored (cleared first, one
     *                {@code int[3]} per returned triangle, in the same order). If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final Polygon2D polygon, final List<int[]> indices)
            throws TriangulatorException {
        return triangulate(polygon.getVertices(), indices);
    }

    /**
     * Triangulates a polygon formed by provided ordered vertices.
     *
     * @param vertices List of points considered as ordered vertices of a polygon.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a polygon formed by provided ordered vertices, applying the rules described in the class
     * documentation.
     *
     * @param vertices List of points considered as ordered vertices of a polygon.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first, one
     *                 {@code int[3]} per returned triangle, in the same order). If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices, degenerate polygon or numerical instability).
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        if (n == MIN_VERTICES) {
            final var area = Triangle2D.signedArea(vertices.get(0), vertices.get(1), vertices.get(2));
            if (!Double.isFinite(area) || area == 0.0) {
                // colinear or repeated vertices, points at infinity or non-finite coordinates
                throw new TriangulatorException("degenerate triangle");
            }
            return build(vertices, new int[][]{{0, 1, 2}}, indices);
        }

        if (n == QUAD_VERTICES) {
            final var split = selectQuadSplit(vertices,
                    (i, j, k) -> Triangle2D.smallestAngle(vertices.get(i), vertices.get(j), vertices.get(k)));
            if (split.length > 0) {
                return build(vertices, split, indices);
            }
        }

        try {
            if (Polygon2D.isConvex(vertices, DelaunayTriangulator2D.RELATIVE_TOLERANCE)) {
                return delaunayTriangulator.triangulate(vertices, indices);
            }
            return constrainedTriangulator.triangulate(vertices, indices);
        } catch (final TriangulatorException ignore) {
            return triangulateWithVanGogh(vertices, indices);
        }
    }

    /**
     * Chooses how to split a quadrilateral into two triangles. A diagonal is valid when both triangles have the
     * same orientation as the quadrilateral and are not degenerate. Among valid diagonals, the one maximising the
     * smallest interior angle of both triangles is chosen.
     *
     * @param quad    4 points of the (projected) quadrilateral, used to check orientations.
     * @param quality computes the smallest interior angle of the triangle formed by 3 vertices of the quad.
     * @return the vertex indices of the two triangles, or an empty array if there is no valid diagonal.
     */
    static int[][] selectQuadSplit(final List<Point2D> quad, final TriangleQuality quality) {
        final var quadSign = Math.signum(signedArea(quad, 0, 1, 2) + signedArea(quad, 0, 2, 3));
        final var candidates = new int[][][]{
                {{0, 1, 2}, {0, 2, 3}},
                {{0, 1, 3}, {1, 2, 3}}
        };

        var best = new int[0][];
        var bestAngle = Double.NEGATIVE_INFINITY;
        for (final var candidate : candidates) {
            final var first = candidate[0];
            final var second = candidate[1];
            if (quadSign * signedArea(quad, first[0], first[1], first[2]) > 0.0
                    && quadSign * signedArea(quad, second[0], second[1], second[2]) > 0.0) {
                final var angle = Math.min(quality.smallestAngle(first[0], first[1], first[2]),
                        quality.smallestAngle(second[0], second[1], second[2]));
                if (angle > bestAngle) {
                    bestAngle = angle;
                    best = candidate;
                }
            }
        }
        return best;
    }

    /**
     * Triangulates provided vertices with the Van Gogh (ear clipping) method, which requires counterclockwise
     * vertices: if it fails on a clockwise polygon (negative shoelace area), the polygon is triangulated again in
     * reversed order and its indices are mapped back to the original order.
     *
     * @param vertices ordered polygon vertices.
     * @param indices  list where indices of original vertices of each triangle will be stored (cleared first), or
     *                 null.
     * @return triangles using the original vertices.
     * @throws TriangulatorException if triangulation cannot be done.
     */
    List<Triangle2D> triangulateWithVanGogh(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        try {
            return vanGoghTriangulator.triangulate(vertices, indices);
        } catch (final TriangulatorException e) {
            if (!isClockwise(vertices)) {
                throw e;
            }
        }

        final var n = vertices.size();
        final var reversed = new ArrayList<>(vertices);
        Collections.reverse(reversed);
        final var reversedIndices = new ArrayList<int[]>();
        final var result = vanGoghTriangulator.triangulate(reversed, reversedIndices);
        if (indices != null) {
            indices.clear();
            for (final var tri : reversedIndices) {
                indices.add(new int[]{n - 1 - tri[0], n - 1 - tri[1], n - 1 - tri[2]});
            }
        }
        return result;
    }

    /**
     * Indicates whether ordered polygon vertices are clockwise, i.e. their shoelace (signed) area is negative.
     *
     * @param vertices ordered polygon vertices.
     * @return true if vertices are clockwise, false otherwise.
     */
    private static boolean isClockwise(final List<Point2D> vertices) {
        final var n = vertices.size();
        var twiceArea = 0.0;
        for (var i = 0; i < n; i++) {
            final var p = vertices.get(i);
            final var q = vertices.get((i + 1) % n);
            twiceArea += p.getInhomX() * q.getInhomY() - q.getInhomX() * p.getInhomY();
        }
        return twiceArea < 0.0;
    }

    /**
     * Builds triangles from vertex indices, storing the indices when requested.
     *
     * @param vertices polygon vertices.
     * @param tris     vertex indices of each triangle.
     * @param indices  list where indices are stored (cleared first), or null.
     * @return triangles.
     */
    private static List<Triangle2D> build(final List<Point2D> vertices, final int[][] tris,
                                          final List<int[]> indices) {
        if (indices != null) {
            indices.clear();
        }
        final var result = new ArrayList<Triangle2D>(tris.length);
        for (final var tri : tris) {
            result.add(new Triangle2D(vertices.get(tri[0]), vertices.get(tri[1]), vertices.get(tri[2])));
            if (indices != null) {
                indices.add(tri.clone());
            }
        }
        return result;
    }

    /**
     * Signed area of the triangle formed by 3 points of a list.
     *
     * @param points points.
     * @param i      index of first vertex.
     * @param j      index of second vertex.
     * @param k      index of third vertex.
     * @return signed area, positive if counter-clockwise.
     */
    private static double signedArea(final List<Point2D> points, final int i, final int j, final int k) {
        return Triangle2D.signedArea(points.get(i), points.get(j), points.get(k));
    }

    /**
     * Computes the quality (smallest interior angle) of a triangle given by 3 vertex indices.
     */
    @FunctionalInterface
    interface TriangleQuality {

        /**
         * Computes the smallest interior angle of the triangle formed by provided vertices.
         *
         * @param i index of first vertex.
         * @param j index of second vertex.
         * @param k index of third vertex.
         * @return smallest interior angle in radians.
         */
        double smallestAngle(int i, int j, int k);
    }
}
