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
import java.util.List;

/**
 * Triangulator for 3D polygons that automatically picks the most suitable method for each polygon.
 * Vertices are always treated as an ordered polygon (so the boundary is preserved), applying these rules:
 * <ul>
 *     <li>3 vertices: the triangle itself is returned (indices {@code {0, 1, 2}}), unless it is degenerate
 *     (zero area or non-finite coordinates), in which case a {@link TriangulatorException} is raised.</li>
 *     <li>4 vertices: the quadrilateral is split along the valid diagonal that maximises the smallest interior
 *     angle of the two resulting triangles (for a concave quadrilateral the only valid diagonal is the one
 *     through the reflex vertex). Diagonals are validated on the planar projection of the quadrilateral.</li>
 *     <li>Convex polygons with more vertices: {@link DelaunayTriangulator3D}.</li>
 *     <li>Any other polygon: {@link ConstrainedDelaunayTriangulator3D}.</li>
 *     <li>If any of the previous methods fails, {@link VanGoghTriangulator3D} is used as a fallback.</li>
 * </ul>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-automatic.html">Triangulation: automatic method</a>.
 */
public class AutomaticTriangulator3D extends Triangulator3D {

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
    private final ConstrainedDelaunayTriangulator3D constrainedTriangulator =
            new ConstrainedDelaunayTriangulator3D();

    /**
     * Triangulator used as a fallback when any other method fails.
     */
    private final VanGoghTriangulator3D vanGoghTriangulator = new VanGoghTriangulator3D();

    /**
     * Constructor.
     */
    public AutomaticTriangulator3D() {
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
     * Triangulates provided polygon by dividing it into a set of triangles, also reporting the vertex indices
     * of each triangle.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original vertices will be stored (cleared first, one {@code int[3]}
     *                per returned triangle, in the same order). If null, indices won't be stored.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon, final List<int[]> indices)
            throws TriangulatorException {
        return triangulate(polygon.getVertices(), indices);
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
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var n = vertices.size();
        if (n < MIN_VERTICES) {
            throw new TriangulatorException();
        }

        if (n == MIN_VERTICES) {
            final var area = Triangle3D.area(vertices.get(0), vertices.get(1), vertices.get(2));
            if (!Double.isFinite(area) || area == 0.0) {
                // colinear or repeated vertices, points at infinity or non-finite coordinates
                throw new TriangulatorException("degenerate triangle");
            }
            return build(vertices, new int[][]{{0, 1, 2}}, indices);
        }

        try {
            if (n == QUAD_VERTICES) {
                final var projected = new PlanarProjection(vertices).project(vertices);
                final var split = AutomaticTriangulator2D.selectQuadSplit(projected,
                        (i, j, k) -> Triangle3D.smallestAngle(vertices.get(i), vertices.get(j), vertices.get(k)));
                if (split.length > 0) {
                    return build(vertices, split, indices);
                }
            }

            if (Polygon3D.isConvex(vertices, DelaunayTriangulator2D.RELATIVE_TOLERANCE)) {
                return ProjectedTriangulation.triangulate(delaunayTriangulator, new PlanarProjection(vertices),
                        vertices, indices);
            }
            return constrainedTriangulator.triangulate(vertices, indices);
        } catch (final TriangulatorException ignore) {
            return vanGoghTriangulator.triangulate(vertices, indices);
        }
    }

    /**
     * Builds triangles from vertex indices, storing the indices when requested.
     *
     * @param vertices polygon vertices.
     * @param tris     vertex indices of each triangle.
     * @param indices  list where indices are stored (cleared first), or null.
     * @return triangles.
     */
    private static List<Triangle3D> build(final List<Point3D> vertices, final int[][] tris,
                                          final List<int[]> indices) {
        if (indices != null) {
            indices.clear();
        }
        final var result = new ArrayList<Triangle3D>(tris.length);
        for (final var tri : tris) {
            result.add(new Triangle3D(vertices.get(tri[0]), vertices.get(tri[1]), vertices.get(tri[2])));
            if (indices != null) {
                indices.add(tri.clone());
            }
        }
        return result;
    }
}
