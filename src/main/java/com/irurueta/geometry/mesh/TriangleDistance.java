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
package com.irurueta.geometry.mesh;

/**
 * Computes the distance from a point to a solid triangle, including its interior.
 * <p>
 * {@link com.irurueta.geometry.Triangle3D#getShortestDistance} cannot be used for this purpose, because it only
 * measures to the boundary of a triangle and not to its interior.
 * <p>
 * The closest point is located by its Voronoi region, as described by Ericson in "Real-Time Collision Detection",
 * section 5.1.5. Degenerate triangles (points or segments) are also supported.
 */
final class TriangleDistance {

    /**
     * Number of values needed to define a triangle.
     */
    static final int VALUES_PER_TRIANGLE = 9;

    /**
     * Threshold on the squared sine of the angle at the first corner below which a triangle is considered degenerate.
     */
    private static final double DEGENERATE_THRESHOLD = 1e-24;

    /**
     * Constructor. Prevents instantiation.
     */
    private TriangleDistance() {
    }

    /**
     * Computes the squared distance from a point to a solid triangle. The result depends on the corner order only by
     * rounding errors.
     *
     * @param px        x coordinate of the point.
     * @param py        y coordinate of the point.
     * @param pz        z coordinate of the point.
     * @param triangles array containing the coordinates x, y, z of the three corners of the triangle.
     * @param offset    position of the first coordinate of the triangle within the array.
     * @return squared distance from the point to the triangle.
     */
    static double squaredDistance(final double px, final double py, final double pz, final double[] triangles,
                                  final int offset) {
        final var ax = triangles[offset];
        final var ay = triangles[offset + 1];
        final var az = triangles[offset + 2];
        final var bx = triangles[offset + 3];
        final var by = triangles[offset + 4];
        final var bz = triangles[offset + 5];
        final var cx = triangles[offset + 6];
        final var cy = triangles[offset + 7];
        final var cz = triangles[offset + 8];

        final var abx = bx - ax;
        final var aby = by - ay;
        final var abz = bz - az;
        final var acx = cx - ax;
        final var acy = cy - ay;
        final var acz = cz - az;
        final var nx = aby * acz - abz * acy;
        final var ny = abz * acx - abx * acz;
        final var nz = abx * acy - aby * acx;
        final var squaredNorm = nx * nx + ny * ny + nz * nz;
        if (squaredNorm <= DEGENERATE_THRESHOLD * (abx * abx + aby * aby + abz * abz)
                * (acx * acx + acy * acy + acz * acz)) {
            return squaredDistanceToBoundary(px, py, pz, triangles, offset);
        }

        final var apx = px - ax;
        final var apy = py - ay;
        final var apz = pz - az;
        final var d1 = abx * apx + aby * apy + abz * apz;
        final var d2 = acx * apx + acy * apy + acz * apz;
        if (d1 <= 0.0 && d2 <= 0.0) {
            // vertex region of a
            return apx * apx + apy * apy + apz * apz;
        }

        final var bpx = px - bx;
        final var bpy = py - by;
        final var bpz = pz - bz;
        final var d3 = abx * bpx + aby * bpy + abz * bpz;
        final var d4 = acx * bpx + acy * bpy + acz * bpz;
        if (d3 >= 0.0 && d4 <= d3) {
            // vertex region of b
            return bpx * bpx + bpy * bpy + bpz * bpz;
        }

        final var cpx = px - cx;
        final var cpy = py - cy;
        final var cpz = pz - cz;
        final var d5 = abx * cpx + aby * cpy + abz * cpz;
        final var d6 = acx * cpx + acy * cpy + acz * cpz;
        if (d6 >= 0.0 && d5 <= d6) {
            // vertex region of c
            return cpx * cpx + cpy * cpy + cpz * cpz;
        }

        // barycentric coordinates (times the squared norm of the normal) are computed as triple products, which
        // suffer less cancellation on slivers than differences of products of dot products
        final var va = tripleProduct(nx, ny, nz, bpx, bpy, bpz, cpx, cpy, cpz);
        final var vb = tripleProduct(nx, ny, nz, cpx, cpy, cpz, apx, apy, apz);
        final var vc = tripleProduct(nx, ny, nz, apx, apy, apz, bpx, bpy, bpz);
        if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
            // edge region of ab
            return squaredDistanceToSegment(apx, apy, apz, abx, aby, abz);
        }
        if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
            // edge region of ac
            return squaredDistanceToSegment(apx, apy, apz, acx, acy, acz);
        }
        if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
            // edge region of bc
            return squaredDistanceToSegment(bpx, bpy, bpz, cx - bx, cy - by, cz - bz);
        }
        if (va >= 0.0 && vb >= 0.0 && vc >= 0.0) {
            // interior region: distance to the plane. Interpolating the closest point is less accurate on slivers
            final var dot = nx * apx + ny * apy + nz * apz;
            return dot * dot / squaredNorm;
        }

        // rounding errors prevented finding the region
        return squaredDistanceToBoundary(px, py, pz, triangles, offset);
    }

    /**
     * Computes the squared distance from a point to a segment, both expressed relative to the start of the segment.
     *
     * @param px x coordinate of the point relative to the start of the segment.
     * @param py y coordinate of the point relative to the start of the segment.
     * @param pz z coordinate of the point relative to the start of the segment.
     * @param dx x coordinate of the end of the segment relative to its start.
     * @param dy y coordinate of the end of the segment relative to its start.
     * @param dz z coordinate of the end of the segment relative to its start.
     * @return squared distance from the point to the segment.
     */
    static double squaredDistanceToSegment(
            final double px, final double py, final double pz, final double dx, final double dy, final double dz) {
        final var dot = px * dx + py * dy + pz * dz;
        if (dot <= 0.0) {
            return px * px + py * py + pz * pz;
        }

        final var squaredLength = dx * dx + dy * dy + dz * dz;
        if (dot >= squaredLength) {
            final var ex = px - dx;
            final var ey = py - dy;
            final var ez = pz - dz;
            return ex * ex + ey * ey + ez * ez;
        }

        // distance to the line, which is more accurate than interpolating the closest point
        final var crossX = py * dz - pz * dy;
        final var crossY = pz * dx - px * dz;
        final var crossZ = px * dy - py * dx;
        return (crossX * crossX + crossY * crossY + crossZ * crossZ) / squaredLength;
    }

    /**
     * Computes the dot product of a vector n with the cross product of vectors u and v.
     *
     * @param nx x component of n.
     * @param ny y component of n.
     * @param nz z component of n.
     * @param ux x component of u.
     * @param uy y component of u.
     * @param uz z component of u.
     * @param vx x component of v.
     * @param vy y component of v.
     * @param vz z component of v.
     * @return triple product.
     */
    private static double tripleProduct(
            final double nx, final double ny, final double nz, final double ux, final double uy, final double uz,
            final double vx, final double vy, final double vz) {
        return nx * (uy * vz - uz * vy) + ny * (uz * vx - ux * vz) + nz * (ux * vy - uy * vx);
    }

    /**
     * Computes the squared distance from a point to the three sides of a triangle.
     *
     * @param px        x coordinate of the point.
     * @param py        y coordinate of the point.
     * @param pz        z coordinate of the point.
     * @param triangles array containing the corners of the triangle.
     * @param offset    position of the first coordinate of the triangle within the array.
     * @return squared distance to the closest side.
     */
    private static double squaredDistanceToBoundary(
            final double px, final double py, final double pz, final double[] triangles, final int offset) {
        var result = Double.POSITIVE_INFINITY;
        for (var i = 0; i < VALUES_PER_TRIANGLE; i += 3) {
            final var start = offset + i;
            final var end = offset + (i + 3) % VALUES_PER_TRIANGLE;
            result = Math.min(result, squaredDistanceToSegment(
                    px - triangles[start], py - triangles[start + 1], pz - triangles[start + 2],
                    triangles[end] - triangles[start], triangles[end + 1] - triangles[start + 1],
                    triangles[end + 2] - triangles[start + 2]));
        }
        return result;
    }
}
