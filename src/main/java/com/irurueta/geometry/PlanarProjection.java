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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;

import java.util.ArrayList;
import java.util.List;

/**
 * Projects ordered 3D polygon vertices onto a 2D plane.
 * <p>
 * The plane is orthogonal to the Newell normal of the polygon (as described for polygon normals in the OpenFlipper
 * {@code Triangulator} source), which is well defined for planar and non-planar polygons. Vertices are projected
 * along such normal, so strongly non-planar polygons may yield overlapping or inverted projections. The
 * orthonormal basis {@code (u, v)} of the plane is right-handed respect to the normal (u x v = normal), so the
 * orientation of the polygon around its normal is preserved in the projection.
 * <p>
 * The basis is built with a plain cross product, since it only requires a few arithmetic operations on 3
 * components and no matrix algebra from irurueta-algebra is needed.
 * Instances of this class are not thread-safe.
 * <p>
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/triangles-polygons.html#planar-projection">Triangles and Polygons</a> (Newell normal and planar projection).
 */
class PlanarProjection {

    /**
     * Relative tolerance of the Newell normal length respect to the squared polygon scale below which a
     * polygon is considered degenerate.
     */
    private static final double RELATIVE_TOLERANCE = 1e-12;

    /**
     * Message of the exception raised for points at infinity.
     */
    private static final String POINT_AT_INFINITY = "point at infinity";

    /**
     * Unit Newell normal.
     */
    private final double[] normal = new double[3];

    /**
     * First unit vector of the plane basis.
     */
    private final double[] u = new double[3];

    /**
     * Second unit vector of the plane basis.
     */
    private final double[] v = new double[3];

    /**
     * Constructor.
     *
     * @param vertices ordered polygon vertices.
     * @throws TriangulatorException if there are less than 3 vertices, any is not finite or at infinity, or the
     *                               polygon is degenerate (colinear vertices, zero Newell normal).
     */
    PlanarProjection(final List<Point3D> vertices) throws TriangulatorException {
        final var n = vertices.size();
        if (n < Triangulator3D.MIN_VERTICES) {
            throw new TriangulatorException();
        }

        var nx = 0.0;
        var ny = 0.0;
        var nz = 0.0;
        var minX = Double.MAX_VALUE;
        var minY = Double.MAX_VALUE;
        var minZ = Double.MAX_VALUE;
        var maxX = -Double.MAX_VALUE;
        var maxY = -Double.MAX_VALUE;
        var maxZ = -Double.MAX_VALUE;
        for (var i = 0; i < n; i++) {
            final var p = vertices.get(i);
            final var q = vertices.get((i + 1) % n);
            if (p.isAtInfinity() || q.isAtInfinity()) {
                throw new TriangulatorException(POINT_AT_INFINITY);
            }
            final var px = p.getInhomX();
            final var py = p.getInhomY();
            final var pz = p.getInhomZ();
            final var qx = q.getInhomX();
            final var qy = q.getInhomY();
            final var qz = q.getInhomZ();
            nx += (py - qy) * (pz + qz);
            ny += (pz - qz) * (px + qx);
            nz += (px - qx) * (py + qy);
            minX = Math.min(minX, px);
            minY = Math.min(minY, py);
            minZ = Math.min(minZ, pz);
            maxX = Math.max(maxX, px);
            maxY = Math.max(maxY, py);
            maxZ = Math.max(maxZ, pz);
        }

        final var length = Math.sqrt(nx * nx + ny * ny + nz * nz);
        final var scale = Math.max(maxX - minX, Math.max(maxY - minY, maxZ - minZ));
        if (!Double.isFinite(length) || !Double.isFinite(scale) || length <= RELATIVE_TOLERANCE * scale * scale) {
            throw new TriangulatorException("degenerate polygon");
        }

        computeBasis(nx, ny, nz, length);
    }

    /**
     * Constructor from a plane normal.
     *
     * @param nx     X coordinate of the normal.
     * @param ny     Y coordinate of the normal.
     * @param nz     Z coordinate of the normal.
     * @param length length of the normal.
     */
    private PlanarProjection(final double nx, final double ny, final double nz, final double length) {
        computeBasis(nx, ny, nz, length);
    }

    /**
     * Creates a projection onto the plane that best fits an unordered set of points (total least squares): the
     * normal is the right singular vector of the centred coordinates with the smallest singular value, obtained
     * with the {@link SingularValueDecomposer} of irurueta-algebra. Unlike the Newell normal, the result does not
     * depend on the order of the points. When the Newell normal of the points (in list order) is not negligible,
     * the normal is oriented along it so that ordered inputs keep their orientation.
     *
     * @param points points.
     * @return a projection.
     * @throws TriangulatorException if there are less than 3 points, any is not finite or at infinity, or all
     *                               points are colinear or coincident.
     */
    static PlanarProjection fitPlane(final List<Point3D> points) throws TriangulatorException {
        final var n = points.size();
        if (n < Triangulator3D.MIN_VERTICES) {
            throw new TriangulatorException();
        }

        var cx = 0.0;
        var cy = 0.0;
        var cz = 0.0;
        for (final var p : points) {
            if (p.isAtInfinity()) {
                throw new TriangulatorException(POINT_AT_INFINITY);
            }
            cx += p.getInhomX();
            cy += p.getInhomY();
            cz += p.getInhomZ();
        }
        if (!Double.isFinite(cx) || !Double.isFinite(cy) || !Double.isFinite(cz)) {
            throw new TriangulatorException("non finite point");
        }
        cx /= n;
        cy /= n;
        cz /= n;

        try {
            final var m = new Matrix(n, 3);
            for (var i = 0; i < n; i++) {
                final var p = points.get(i);
                m.setElementAt(i, 0, p.getInhomX() - cx);
                m.setElementAt(i, 1, p.getInhomY() - cy);
                m.setElementAt(i, 2, p.getInhomZ() - cz);
            }
            final var decomposer = new SingularValueDecomposer(m);
            decomposer.decompose();
            final var singularValues = decomposer.getSingularValues();
            var min = 0;
            var max = 0;
            for (var i = 1; i < 3; i++) {
                if (singularValues[i] < singularValues[min]) {
                    min = i;
                }
                if (singularValues[i] > singularValues[max]) {
                    max = i;
                }
            }
            final var middle = 3 - min - max;
            if (min == max || singularValues[middle] <= RELATIVE_TOLERANCE * singularValues[max]) {
                // all points are colinear or coincident
                throw new TriangulatorException("degenerate point set");
            }
            final var v = decomposer.getV();
            var nx = v.getElementAt(0, min);
            var ny = v.getElementAt(1, min);
            var nz = v.getElementAt(2, min);

            final var newell = newellNormal(points);
            if (nx * newell[0] + ny * newell[1] + nz * newell[2] < 0.0) {
                nx = -nx;
                ny = -ny;
                nz = -nz;
            }
            return new PlanarProjection(nx, ny, nz, Math.sqrt(nx * nx + ny * ny + nz * nz));
        } catch (final AlgebraException e) {
            throw new TriangulatorException(e);
        }
    }

    /**
     * Gets the unit Newell normal of the polygon.
     *
     * @return copy of the unit normal.
     */
    double[] getNormal() {
        return normal.clone();
    }

    /**
     * Gets the first unit vector of the plane basis.
     *
     * @return copy of the vector.
     */
    double[] getU() {
        return u.clone();
    }

    /**
     * Gets the second unit vector of the plane basis.
     *
     * @return copy of the vector.
     */
    double[] getV() {
        return v.clone();
    }

    /**
     * Projects provided points onto the plane. Input points are not modified.
     *
     * @param points points to be projected.
     * @return list of inhomogeneous 2D points having the same order as the input.
     */
    List<Point2D> project(final List<Point3D> points) {
        final var result = new ArrayList<Point2D>(points.size());
        for (final var p : points) {
            final var x = p.getInhomX();
            final var y = p.getInhomY();
            final var z = p.getInhomZ();
            result.add(new InhomogeneousPoint2D(
                    x * u[0] + y * u[1] + z * u[2], x * v[0] + y * v[1] + z * v[2]));
        }
        return result;
    }

    /**
     * Computes the (non-normalized) Newell normal of points in list order.
     *
     * @param points points.
     * @return Newell normal.
     */
    private static double[] newellNormal(final List<Point3D> points) {
        final var n = points.size();
        final var result = new double[3];
        for (var i = 0; i < n; i++) {
            final var p = points.get(i);
            final var q = points.get((i + 1) % n);
            result[0] += (p.getInhomY() - q.getInhomY()) * (p.getInhomZ() + q.getInhomZ());
            result[1] += (p.getInhomZ() - q.getInhomZ()) * (p.getInhomX() + q.getInhomX());
            result[2] += (p.getInhomX() - q.getInhomX()) * (p.getInhomY() + q.getInhomY());
        }
        return result;
    }

    /**
     * Computes the unit normal and an orthonormal basis (u, v) of the plane, with u x v = normal.
     *
     * @param nx     X coordinate of the normal.
     * @param ny     Y coordinate of the normal.
     * @param nz     Z coordinate of the normal.
     * @param length length of the normal.
     */
    private void computeBasis(final double nx, final double ny, final double nz, final double length) {
        normal[0] = nx / length;
        normal[1] = ny / length;
        normal[2] = nz / length;

        // helper axis: the one least aligned with the normal
        final var ax = Math.abs(normal[0]);
        final var ay = Math.abs(normal[1]);
        final var az = Math.abs(normal[2]);
        final double hx;
        final double hy;
        final double hz;
        if (ax <= ay && ax <= az) {
            hx = 1.0;
            hy = 0.0;
            hz = 0.0;
        } else if (ay <= az) {
            hx = 0.0;
            hy = 1.0;
            hz = 0.0;
        } else {
            hx = 0.0;
            hy = 0.0;
            hz = 1.0;
        }

        // u = normalize(helper x normal)
        var ux = hy * normal[2] - hz * normal[1];
        var uy = hz * normal[0] - hx * normal[2];
        var uz = hx * normal[1] - hy * normal[0];
        final var ulen = Math.sqrt(ux * ux + uy * uy + uz * uz);
        ux /= ulen;
        uy /= ulen;
        uz /= ulen;
        u[0] = ux;
        u[1] = uy;
        u[2] = uz;

        // v = normal x u
        v[0] = normal[1] * uz - normal[2] * uy;
        v[1] = normal[2] * ux - normal[0] * uz;
        v[2] = normal[0] * uy - normal[1] * ux;
    }
}
