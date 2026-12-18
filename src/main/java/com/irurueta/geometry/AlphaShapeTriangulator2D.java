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
 * Triangulates a cloud of 2D points keeping only the Delaunay triangles whose circumradius is not larger than
 * a given alpha value, which yields the alpha shape of the points. Small alpha values produce shapes that follow
 * the points closely (concavities and holes appear), whereas an infinite alpha value produces the Delaunay
 * triangulation (i.e. the convex hull of the points).
 * <p>
 * Unless a value is set with {@link #setAlpha(double)}, alpha is computed automatically on each call from the
 * points to triangulate using {@link AutomaticAlpha#forPoints2D(List)}, hence results are deterministic.
 * <p>
 * Polygons are triangulated by delegating to {@link ConstrainedDelaunayTriangulator2D}, since the alpha shape
 * concept only applies to point clouds.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-alpha-shapes.html#alpha-shapes">Triangulation: alpha shapes</a> and the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-edelsbrunner-alpha-2d">bib-edelsbrunner-alpha-2d</a>.
 */
public class AlphaShapeTriangulator2D extends Triangulator2D {

    /**
     * Alpha value, or NaN when it must be computed automatically on each call.
     */
    private double alpha = Double.NaN;

    /**
     * Triangulator used to generate the Delaunay triangles to be filtered.
     */
    private final DelaunayTriangulator2D delaunayTriangulator = new DelaunayTriangulator2D();

    /**
     * Triangulator used to triangulate polygons.
     */
    private final ConstrainedDelaunayTriangulator2D polygonTriangulator = new ConstrainedDelaunayTriangulator2D();

    /**
     * Constructor.
     */
    public AlphaShapeTriangulator2D() {
        // no action needed
    }

    /**
     * Gets the alpha value, which is the maximum circumradius of the kept triangles.
     *
     * @return alpha value, or NaN if it is computed automatically on each call.
     */
    public double getAlpha() {
        return alpha;
    }

    /**
     * Sets the alpha value, which is the maximum circumradius of the kept triangles.
     *
     * @param alpha alpha value, must be strictly positive (positive infinity is allowed).
     * @throws IllegalArgumentException if alpha is not strictly positive (or is NaN).
     */
    public void setAlpha(final double alpha) {
        if (alpha <= 0.0 || Double.isNaN(alpha)) {
            throw new IllegalArgumentException("alpha must be strictly positive");
        }
        this.alpha = alpha;
    }

    /**
     * Indicates whether alpha is computed automatically on each call, which is the default.
     *
     * @return true if alpha is computed automatically, false if a value has been set.
     */
    public boolean isAutomaticAlpha() {
        return Double.isNaN(alpha);
    }

    /**
     * Makes alpha be computed automatically on each call from the points to triangulate, discarding any value
     * previously set.
     */
    public void setAutomaticAlpha() {
        alpha = Double.NaN;
    }

    /**
     * Gets the triangulator method.
     *
     * @return triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR;
    }

    /**
     * Triangulates a polygon delegating to {@link ConstrainedDelaunayTriangulator2D}.
     *
     * @param polygon polygon to be triangulated.
     * @return list of triangles.
     * @throws TriangulatorException if triangulation fails.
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
        return polygonTriangulator.triangulate(polygon.getVertices(), indices);
    }

    /**
     * Triangulates a cloud of points keeping the Delaunay triangles whose circumradius is not larger than alpha.
     *
     * @param vertices points to be triangulated.
     * @return list of counter-clockwise triangles using the original point instances.
     * @throws TriangulatorException if triangulation fails or no triangle remains for the alpha value.
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Triangulates a cloud of points keeping the Delaunay triangles whose circumradius is not larger than alpha.
     *
     * @param vertices points to be triangulated.
     * @param indices  if not null, it is cleared and receives, for each returned triangle, the indices of its
     *                 vertices in the vertices list.
     * @return list of counter-clockwise triangles using the original point instances.
     * @throws TriangulatorException if triangulation fails or no triangle remains for the alpha value.
     */
    @Override
    public List<Triangle2D> triangulate(final List<Point2D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var triangles = delaunayTriangulator.triangulateForVoronoi(vertices).triangles();
        final var maxRadius = !isAutomaticAlpha() ? alpha : AutomaticAlpha.forPoints2D(vertices);

        final var kept = new ArrayList<int[]>(triangles.size());
        for (final var triangle : triangles) {
            if (circumradius(vertices.get(triangle[0]), vertices.get(triangle[1]), vertices.get(triangle[2]))
                    <= maxRadius) {
                kept.add(triangle);
            }
        }
        if (kept.isEmpty()) {
            throw new TriangulatorException("no triangle has a circumradius not larger than alpha " + maxRadius);
        }
        return DelaunayTriangulator2D.buildTriangles(vertices, kept, indices);
    }

    /**
     * Computes the circumradius of a triangle.
     *
     * @param p1 first vertex.
     * @param p2 second vertex.
     * @param p3 third vertex.
     * @return circumradius or positive infinity for degenerate triangles.
     */
    private static double circumradius(final Point2D p1, final Point2D p2, final Point2D p3) {
        final var a = p1.distanceTo(p2);
        final var b = p2.distanceTo(p3);
        final var c = p3.distanceTo(p1);
        final var area = Math.abs(Triangle2D.signedArea(p1, p2, p3));
        if (area == 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        return a * b * c / (4.0 * area);
    }
}
