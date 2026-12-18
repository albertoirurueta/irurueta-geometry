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

import java.util.List;

/**
 * Triangulator of 3D vertices using a Delaunay triangulation. The list overloads treat the vertices as a point
 * set (Delaunay triangulation of their convex hull, see {@link DelaunayTriangulator2D}), whereas the
 * {@link #triangulate(Polygon3D)} and {@link #triangulate(Polygon3D, List)} overloads preserve the polygon
 * boundary: a polygon whose projection is convex uses the pure algorithm and a non-convex one uses the boundary
 * preserving constrained algorithm.
 * <p>
 * Polygon vertices (planar or not) are projected onto the plane orthogonal to their Newell normal (see Newell
 * method as described in the OpenFlipper {@code Triangulator} documentation). Point sets (list overloads) are
 * projected onto their best fitting plane (smallest singular vector of the centred coordinates), so the result does
 * not depend on the order of the points. The 2D triangulator is then executed and the resulting triangles are
 * mapped back to the original 3D vertices, so every output triangle uses original vertices. Strongly non-planar
 * inputs may yield overlapping or inverted projections.
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * The 2D triangulation is the incremental Delaunay algorithm of Press et al., Numerical Recipes, 3rd ed.,
 * Cambridge University Press, 2007 (see DelaunayTriangulator2D). The mathematical details are explained in
 * the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-delaunay.html">Triangulation: Delaunay</a> (see also the bibliography entry
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-nr-delaunay">bib-nr-delaunay</a>).
 */
public class DelaunayTriangulator3D extends Triangulator3D {

    /**
     * 2D triangulator, reused between calls.
     */
    private final DelaunayTriangulator2D triangulator2D = new DelaunayTriangulator2D();

    /**
     * Constructor.
     */
    public DelaunayTriangulator3D() {
        // no action needed
    }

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
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon) throws TriangulatorException {
        return triangulate(polygon, null);
    }

    /**
     * Triangulates provided polygon by dividing it into a set of triangles, also reporting the vertex indices
     * of each triangle.
     * The polygon boundary is preserved.
     *
     * @param polygon Polygon to be triangulated.
     * @param indices List where indices of original vertices will be stored. The list is cleared first and
     *                one {@code int[3]} is added per resulting triangle, in the same order as the returned
     *                triangles. Each index refers to a position in {@code polygon.getVertices()}. Notice
     *                that vertices indices might be repeated because vertices might appear in
     *                more than one triangle after triangulation. If this parameter is null,
     *                indices won't be stored in this list.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     *                               Usually this indicates numerical instability or polygon degeneracy.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon, final List<int[]> indices)
            throws TriangulatorException {
        return ProjectedTriangulation.triangulatePolygon(triangulator2D, polygon.getVertices(), indices);
    }

    /**
     * Triangulates a set of vertices.
     *
     * @param vertices List of 3D points.
     * @return List of triangles using the original vertices.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices or degenerate vertices).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a set of vertices.
     *
     * @param vertices List of 3D points.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first).
     *                 If null, indices won't be stored.
     * @return List of triangles using the original vertices.
     * @throws TriangulatorException Raised if triangulation cannot be done (less than {@link #MIN_VERTICES}
     *                               vertices or degenerate vertices).
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        return ProjectedTriangulation.triangulate(triangulator2D, PlanarProjection.fitPlane(vertices), vertices,
                indices);
    }
}
