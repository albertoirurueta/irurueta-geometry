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
 * Error quadrics of the vertices of a mesh, as described by Garland and Heckbert in "Surface Simplification Using
 * Quadric Error Metrics".
 * <p>
 * The quadric of a vertex is the weighted sum of the squared distances to a set of planes. It is stored as the 10
 * values of a symmetric 4x4 matrix, and all vertices share a single array. Coordinates are internally relative to a
 * centre, typically the one of the bounding box of the mesh, so that meshes far away from the origin keep their
 * precision. All coordinates received and returned by this class are absolute.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class ErrorQuadrics {

    /**
     * Number of values needed to store the quadric of one vertex.
     */
    static final int VALUES_PER_QUADRIC = 10;

    /**
     * Smallest determinant, relative to the cube of the mean eigenvalue, for the optimal position to be defined.
     */
    private static final double DETERMINANT_THRESHOLD = 1e-10;

    /**
     * Fraction of the trace multiplied by the squared diagonal of the mesh below which a cost is rounding noise.
     */
    private static final double NOISE_FACTOR = 1e-13;

    /**
     * Index of the squared x term.
     */
    private static final int XX = 0;

    /**
     * Index of the product of x and y.
     */
    private static final int XY = 1;

    /**
     * Index of the product of x and z.
     */
    private static final int XZ = 2;

    /**
     * Index of the linear x term.
     */
    private static final int XW = 3;

    /**
     * Index of the squared y term.
     */
    private static final int YY = 4;

    /**
     * Index of the product of y and z.
     */
    private static final int YZ = 5;

    /**
     * Index of the linear y term.
     */
    private static final int YW = 6;

    /**
     * Index of the squared z term.
     */
    private static final int ZZ = 7;

    /**
     * Index of the linear z term.
     */
    private static final int ZW = 8;

    /**
     * Index of the constant term.
     */
    private static final int WW = 9;

    /**
     * Quadrics of all vertices, {@link #VALUES_PER_QUADRIC} consecutive values per vertex.
     */
    private final double[] values;

    /**
     * X coordinate of the centre.
     */
    private final double centerX;

    /**
     * Y coordinate of the centre.
     */
    private final double centerY;

    /**
     * Z coordinate of the centre.
     */
    private final double centerZ;

    /**
     * Constructor. All quadrics are initially zero.
     *
     * @param numberOfVertices number of vertices.
     * @param centerX          x coordinate of the centre that coordinates are internally relative to.
     * @param centerY          y coordinate of the centre.
     * @param centerZ          z coordinate of the centre.
     */
    ErrorQuadrics(final int numberOfVertices, final double centerX, final double centerY, final double centerZ) {
        values = new double[VALUES_PER_QUADRIC * numberOfVertices];
        this.centerX = centerX;
        this.centerY = centerY;
        this.centerZ = centerZ;
    }

    /**
     * Adds a weighted plane to the quadric of a vertex.
     *
     * @param vertex vertex index.
     * @param nx     x component of the unit normal of the plane.
     * @param ny     y component of the unit normal of the plane.
     * @param nz     z component of the unit normal of the plane.
     * @param px     x coordinate of any point of the plane.
     * @param py     y coordinate of any point of the plane.
     * @param pz     z coordinate of any point of the plane.
     * @param weight non-negative weight of the plane.
     */
    void addPlane(final int vertex, final double nx, final double ny, final double nz, final double px,
                  final double py, final double pz, final double weight) {
        final var d = -(nx * (px - centerX) + ny * (py - centerY) + nz * (pz - centerZ));
        final var offset = VALUES_PER_QUADRIC * vertex;
        values[offset + XX] += weight * nx * nx;
        values[offset + XY] += weight * nx * ny;
        values[offset + XZ] += weight * nx * nz;
        values[offset + XW] += weight * nx * d;
        values[offset + YY] += weight * ny * ny;
        values[offset + YZ] += weight * ny * nz;
        values[offset + YW] += weight * ny * d;
        values[offset + ZZ] += weight * nz * nz;
        values[offset + ZW] += weight * nz * d;
        values[offset + WW] += weight * d * d;
    }

    /**
     * Adds the quadric of one vertex to the quadric of another one.
     *
     * @param target index of the vertex whose quadric is increased.
     * @param source index of the vertex whose quadric is added. It is not modified.
     */
    void add(final int target, final int source) {
        final var targetOffset = VALUES_PER_QUADRIC * target;
        final var sourceOffset = VALUES_PER_QUADRIC * source;
        for (var i = 0; i < VALUES_PER_QUADRIC; i++) {
            values[targetOffset + i] += values[sourceOffset + i];
        }
    }

    /**
     * Computes the cost of merging two vertices at a given position, which is the value of the sum of both quadrics at
     * that position.
     *
     * @param p first vertex index.
     * @param q second vertex index, different from the first one.
     * @param x x coordinate of the position.
     * @param y y coordinate of the position.
     * @param z z coordinate of the position.
     * @return weighted sum of squared distances to the planes of both vertices, never negative.
     */
    double cost(final int p, final int q, final double x, final double y, final double z) {
        final var dx = x - centerX;
        final var dy = y - centerY;
        final var dz = z - centerZ;
        final var result = dx * (sum(p, q, XX) * dx + 2.0 * (sum(p, q, XY) * dy + sum(p, q, XZ) * dz
                + sum(p, q, XW)))
                + dy * (sum(p, q, YY) * dy + 2.0 * (sum(p, q, YZ) * dz + sum(p, q, YW)))
                + dz * (sum(p, q, ZZ) * dz + 2.0 * sum(p, q, ZW))
                + sum(p, q, WW);
        return Math.max(result, 0.0);
    }

    /**
     * Computes the position that minimizes the cost of merging two vertices.
     * <p>
     * The 3x3 system is solved in closed form, without allocating memory, because it is solved several times per edge.
     * {@code com.irurueta.algebra.Utils.solve} is not used because it allocates matrices and it tests singularity with
     * a tolerance that does not depend on the scale of the mesh.
     *
     * @param p      first vertex index.
     * @param q      second vertex index, different from the first one.
     * @param result array of length 3 or more where the coordinates x, y, z of the position are stored. It is not
     *               modified when the position is not defined.
     * @return {@code true} if the position is defined, {@code false} if the planes of both vertices do not determine a
     * single point well enough (for instance, when they are all parallel to a line).
     */
    boolean optimalPosition(final int p, final int q, final double[] result) {
        final var xx = sum(p, q, XX);
        final var xy = sum(p, q, XY);
        final var xz = sum(p, q, XZ);
        final var yy = sum(p, q, YY);
        final var yz = sum(p, q, YZ);
        final var zz = sum(p, q, ZZ);

        // cofactors of the symmetric matrix
        final var cxx = yy * zz - yz * yz;
        final var cxy = xz * yz - xy * zz;
        final var cxz = xy * yz - xz * yy;
        final var determinant = xx * cxx + xy * cxy + xz * cxz;
        final var meanEigenvalue = (xx + yy + zz) / 3;
        if (determinant <= DETERMINANT_THRESHOLD * meanEigenvalue * meanEigenvalue * meanEigenvalue) {
            return false;
        }

        final var cyy = xx * zz - xz * xz;
        final var cyz = xy * xz - xx * yz;
        final var czz = xx * yy - xy * xy;
        final var xw = sum(p, q, XW);
        final var yw = sum(p, q, YW);
        final var zw = sum(p, q, ZW);
        result[0] = centerX - (cxx * xw + cxy * yw + cxz * zw) / determinant;
        result[1] = centerY - (cxy * xw + cyy * yw + cyz * zw) / determinant;
        result[2] = centerZ - (cxz * xw + cyz * yw + czz * zw) / determinant;
        return true;
    }

    /**
     * Computes the value below which a cost of merging two vertices is only rounding noise and must be considered zero.
     * Without this, the edges of flat areas would be sorted randomly.
     *
     * @param p        first vertex index.
     * @param q        second vertex index, different from the first one.
     * @param diagonal length of the diagonal of the bounding box of the mesh.
     * @return the noise threshold.
     */
    double noiseThreshold(final int p, final int q, final double diagonal) {
        return NOISE_FACTOR * (sum(p, q, XX) + sum(p, q, YY) + sum(p, q, ZZ)) * diagonal * diagonal;
    }

    /**
     * Adds one of the values of the quadrics of two vertices.
     *
     * @param p     first vertex index.
     * @param q     second vertex index.
     * @param index index of the value within a quadric.
     * @return the sum of both values.
     */
    private double sum(final int p, final int q, final int index) {
        return values[VALUES_PER_QUADRIC * p + index] + values[VALUES_PER_QUADRIC * q + index];
    }
}
