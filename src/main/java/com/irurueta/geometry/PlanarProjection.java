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
 */
class PlanarProjection {

    /**
     * Relative tolerance of the Newell normal length respect to the squared polygon scale below which a
     * polygon is considered degenerate.
     */
    private static final double RELATIVE_TOLERANCE = 1e-12;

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
                throw new TriangulatorException("point at infinity");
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
}
