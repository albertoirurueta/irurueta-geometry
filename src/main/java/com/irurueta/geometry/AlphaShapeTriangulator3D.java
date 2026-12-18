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

import java.util.List;

/**
 * Triangulates a cloud of 3D points keeping only the Delaunay tetrahedra whose circumsphere radius is not larger
 * than a given alpha value, which yields the alpha shape of the points, and returns the triangles of its boundary
 * surface. Small alpha values produce shapes that follow the points closely (concavities and holes appear),
 * whereas an infinite alpha value produces the convex hull of the points.
 * <p>
 * The result is regularised: only the solid part of the alpha shape is considered, so the returned triangles are
 * the faces of exactly one kept tetrahedron (their neighbour is absent or not kept), and they are oriented
 * counter-clockwise when seen from outside, so that their normal points outwards. Points that are not a vertex of
 * any kept tetrahedron do not appear in the result.
 * <p>
 * Unless a value is set with {@link #setAlpha(double)}, alpha is computed automatically on each call from the
 * points to triangulate using {@link AutomaticAlpha#forPoints3D(List)}, hence results are deterministic.
 * <p>
 * If there are fewer than four vertices, or all of them are coplanar, there is no volume and the triangulation
 * falls back to {@link DelaunayTriangulator3D}. Polygons are triangulated by delegating to
 * {@link ConstrainedDelaunayTriangulator3D}, since the alpha shape concept only applies to point clouds.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangulation-alpha-shapes.html#alpha-shapes">Triangulation: alpha shapes</a> and the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-edelsbrunner-alpha-3d">bib-edelsbrunner-alpha-3d</a>.
 */
public class AlphaShapeTriangulator3D extends Triangulator3D {

    /**
     * Alpha value, or NaN when it must be computed automatically on each call.
     */
    private double alpha = Double.NaN;

    /**
     * Tetrahedralizer, reused between calls.
     */
    private final DelaunayTetrahedralizer3D tetrahedralizer = new DelaunayTetrahedralizer3D();

    /**
     * Fallback triangulator for coplanar vertices.
     */
    private final DelaunayTriangulator3D coplanarTriangulator = new DelaunayTriangulator3D();

    /**
     * Triangulator used to triangulate polygons.
     */
    private final ConstrainedDelaunayTriangulator3D polygonTriangulator = new ConstrainedDelaunayTriangulator3D();

    /**
     * Constructor.
     */
    public AlphaShapeTriangulator3D() {
        // no action needed
    }

    /**
     * Gets the alpha value, which is the maximum circumsphere radius of the kept tetrahedra.
     *
     * @return alpha value, or NaN if it is computed automatically on each call.
     */
    public double getAlpha() {
        return alpha;
    }

    /**
     * Sets the alpha value, which is the maximum circumsphere radius of the kept tetrahedra.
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
     * Returns triangulator method.
     *
     * @return Triangulator method.
     */
    @Override
    public TriangulatorMethod getMethod() {
        return TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR;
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
        return polygonTriangulator.triangulate(polygon.getVertices(), indices);
    }

    /**
     * Computes the boundary triangles of the alpha shape of a set of vertices.
     *
     * @param vertices List of 3D points.
     * @return List of outward oriented triangles using the original vertices.
     * @throws TriangulatorException Raised if triangulation cannot be done or no tetrahedron remains for the
     *                               alpha value.
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices) throws TriangulatorException {
        return triangulate(vertices, null);
    }

    /**
     * Computes the boundary triangles of the alpha shape of a set of vertices.
     *
     * @param vertices List of 3D points.
     * @param indices  List where indices of original vertices of each triangle will be stored (cleared first).
     *                 If null, indices won't be stored.
     * @return List of outward oriented triangles using the original vertices. If there are fewer than four
     * vertices or all of them are coplanar, the result of {@link DelaunayTriangulator3D} is returned instead.
     * @throws TriangulatorException Raised if triangulation cannot be done or no tetrahedron remains for the
     *                               alpha value.
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final var tetrahedralization = ConvexHullTriangulator3D.tetrahedralizeVolume(tetrahedralizer, vertices);
        if (tetrahedralization == null) {
            return coplanarTriangulator.triangulate(vertices, indices);
        }

        final var maxRadius = !isAutomaticAlpha() ? alpha : AutomaticAlpha.forPoints3D(vertices);
        final var tetrahedra = tetrahedralization.tetrahedra();
        final var kept = new boolean[tetrahedra.size()];
        var anyKept = false;
        for (var t = 0; t < kept.length; t++) {
            final var tetrahedron = tetrahedra.get(t);
            if (circumradius(vertices.get(tetrahedron[0]), vertices.get(tetrahedron[1]),
                    vertices.get(tetrahedron[2]), vertices.get(tetrahedron[3])) <= maxRadius) {
                kept[t] = true;
                anyKept = true;
            }
        }
        if (!anyKept) {
            throw new TriangulatorException("no tetrahedron has a circumradius not larger than alpha " + maxRadius);
        }

        return ConvexHullTriangulator3D.buildTriangles(vertices,
                ConvexHullTriangulator3D.boundaryFaces(tetrahedralization, t -> kept[t]), indices);
    }

    /**
     * Computes the circumsphere radius of a tetrahedron.
     *
     * @param p1 first vertex.
     * @param p2 second vertex.
     * @param p3 third vertex.
     * @param p4 fourth vertex.
     * @return circumradius or positive infinity for degenerate tetrahedra.
     */
    private static double circumradius(final Point3D p1, final Point3D p2, final Point3D p3, final Point3D p4) {
        final var ax = p1.getInhomX() - p4.getInhomX();
        final var ay = p1.getInhomY() - p4.getInhomY();
        final var az = p1.getInhomZ() - p4.getInhomZ();
        final var bx = p2.getInhomX() - p4.getInhomX();
        final var by = p2.getInhomY() - p4.getInhomY();
        final var bz = p2.getInhomZ() - p4.getInhomZ();
        final var cx = p3.getInhomX() - p4.getInhomX();
        final var cy = p3.getInhomY() - p4.getInhomY();
        final var cz = p3.getInhomZ() - p4.getInhomZ();

        // b x c, c x a, a x b
        final var bcx = by * cz - bz * cy;
        final var bcy = bz * cx - bx * cz;
        final var bcz = bx * cy - by * cx;
        final var cax = cy * az - cz * ay;
        final var cay = cz * ax - cx * az;
        final var caz = cx * ay - cy * ax;
        final var abx = ay * bz - az * by;
        final var aby = az * bx - ax * bz;
        final var abz = ax * by - ay * bx;

        final var denominator = 2.0 * (ax * bcx + ay * bcy + az * bcz);
        if (denominator == 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        final var a2 = ax * ax + ay * ay + az * az;
        final var b2 = bx * bx + by * by + bz * bz;
        final var c2 = cx * cx + cy * cy + cz * cz;
        final var ux = (a2 * bcx + b2 * cax + c2 * abx) / denominator;
        final var uy = (a2 * bcy + b2 * cay + c2 * aby) / denominator;
        final var uz = (a2 * bcz + b2 * caz + c2 * abz) / denominator;
        return Math.sqrt(ux * ux + uy * uy + uz * uz);
    }
}
