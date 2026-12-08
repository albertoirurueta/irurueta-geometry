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
 * If alpha is not set, it is computed automatically on each call from the points to triangulate using
 * {@link AutomaticAlpha#forPoints3D(List)}, hence results are deterministic.
 * <p>
 * If all vertices are coplanar there is no volume and the triangulation falls back to
 * {@link DelaunayTriangulator3D}. Polygons are triangulated by delegating to
 * {@link ConstrainedDelaunayTriangulator3D}, since the alpha shape concept only applies to point clouds.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangles-polygons.html#alpha-shapes">Triangles and Polygons</a> and the bibliography entries
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/reference.html#bib-edelsbrunner-alpha-3d">bib-edelsbrunner-alpha-3d</a>.
 */
public class AlphaShapeTriangulator3D extends Triangulator3D {

    /**
     * Alpha value, or null when it must be computed automatically on each call.
     */
    private Double alpha;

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
     * Gets the alpha value, which is the maximum circumsphere radius of the kept tetrahedra.
     *
     * @return alpha value or null if it is computed automatically on each call.
     */
    public Double getAlpha() {
        return alpha;
    }

    /**
     * Sets the alpha value, which is the maximum circumsphere radius of the kept tetrahedra.
     *
     * @param alpha alpha value, must be strictly positive (positive infinity is allowed), or null to compute it
     *              automatically on each call.
     * @throws IllegalArgumentException if alpha is not null and is not strictly positive (or is NaN).
     */
    public void setAlpha(final Double alpha) {
        if (alpha != null && (alpha <= 0.0 || Double.isNaN(alpha))) {
            throw new IllegalArgumentException("alpha must be strictly positive");
        }
        this.alpha = alpha;
    }

    /**
     * Sets the alpha value, which is the maximum circumsphere radius of the kept tetrahedra.
     *
     * @param alpha alpha value, must be strictly positive (positive infinity is allowed).
     * @throws IllegalArgumentException if alpha is not strictly positive (or is NaN).
     */
    public void setAlpha(final double alpha) {
        setAlpha(Double.valueOf(alpha));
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
     * Triangulates a polygon delegating to {@link ConstrainedDelaunayTriangulator3D}.
     *
     * @param polygon Polygon to be triangulated.
     * @return List of triangles forming the polygon that has been triangulated.
     * @throws TriangulatorException Raised if triangulation cannot be done.
     */
    @Override
    public List<Triangle3D> triangulate(final Polygon3D polygon) throws TriangulatorException {
        return polygonTriangulator.triangulate(polygon);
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
     * @return List of outward oriented triangles using the original vertices. If all vertices are coplanar,
     * the result of {@link DelaunayTriangulator3D} is returned instead.
     * @throws TriangulatorException Raised if triangulation cannot be done or no tetrahedron remains for the
     *                               alpha value.
     */
    @Override
    public List<Triangle3D> triangulate(final List<Point3D> vertices, final List<int[]> indices)
            throws TriangulatorException {
        final DelaunayTetrahedralizer3D.Tetrahedralization tetrahedralization;
        try {
            tetrahedralization = tetrahedralizer.tetrahedralize(vertices);
        } catch (final CoplanarPointsException e) {
            return coplanarTriangulator.triangulate(vertices, indices);
        }

        final var maxRadius = alpha != null ? alpha : AutomaticAlpha.forPoints3D(vertices);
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

        final var faces = ConvexHullTriangulator3D.boundaryFaces(tetrahedralization, t -> kept[t]);
        if (indices != null) {
            indices.clear();
        }
        final var result = new ArrayList<Triangle3D>(faces.size());
        for (final var face : faces) {
            result.add(new Triangle3D(vertices.get(face[0]), vertices.get(face[1]), vertices.get(face[2])));
            if (indices != null) {
                indices.add(face);
            }
        }
        return result;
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
