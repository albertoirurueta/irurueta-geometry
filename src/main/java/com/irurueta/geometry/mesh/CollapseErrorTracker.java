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
 * Keeps every original vertex of a mesh being simplified assigned to a triangle of the current surface, so that a
 * change of the surface can be rejected when it would leave one of them farther than a maximum error.
 * <p>
 * Since each vertex is always within the maximum error of its triangle, its distance to the whole surface never
 * exceeds that error.
 * <p>
 * A change is first tried with {@link #test(int[], int, int[], double[], int)} and, if accepted, applied with
 * {@link #commit()}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class CollapseErrorTracker {

    /**
     * Shared list of triangles without assigned vertices.
     */
    private static final int[] NONE = new int[0];

    /**
     * Original positions (x, y, z) of the vertices.
     */
    private final double[] points;

    /**
     * Vertices assigned to each triangle.
     */
    private final int[][] assigned;

    /**
     * Square of the maximum error.
     */
    private final double squaredMaximumError;

    /**
     * Vertices to be reassigned by the tested change.
     */
    private int[] pendingPoints = NONE;

    /**
     * Position, within {@link #testedSurvivors}, of the triangle each pending vertex is reassigned to.
     */
    private int[] pendingTargets = NONE;

    /**
     * Number of pending vertices.
     */
    private int pendingCount;

    /**
     * Triangles replaced by the tested change.
     */
    private int[] testedTriangles;

    /**
     * Number of triangles replaced by the tested change.
     */
    private int testedCount;

    /**
     * Triangles remaining after the tested change.
     */
    private int[] testedSurvivors;

    /**
     * Number of triangles remaining after the tested change.
     */
    private int survivorCount;

    /**
     * Constructor. Assigns every vertex in use to one of its triangles.
     *
     * @param mesh         mesh before any change.
     * @param maximumError maximum distance from an original vertex to the surface.
     */
    CollapseErrorTracker(final CollapseMesh mesh, final double maximumError) {
        squaredMaximumError = maximumError * maximumError;

        final var vertices = mesh.vertexCount();
        points = new double[3 * vertices];
        final var position = new double[3];
        final var sizes = new int[mesh.triangleCount()];
        for (var v = 0; v < vertices; v++) {
            mesh.position(v, position);
            System.arraycopy(position, 0, points, 3 * v, 3);
            if (mesh.valence(v) > 0) {
                sizes[mesh.vertexTriangle(v, 0)]++;
            }
        }

        assigned = new int[sizes.length][];
        for (var t = 0; t < sizes.length; t++) {
            assigned[t] = sizes[t] == 0 ? NONE : new int[sizes[t]];
            sizes[t] = 0;
        }
        for (var v = 0; v < vertices; v++) {
            if (mesh.valence(v) > 0) {
                final var t = mesh.vertexTriangle(v, 0);
                assigned[t][sizes[t]++] = v;
            }
        }
    }

    /**
     * Checks whether every vertex assigned to the triangles being replaced is within the maximum error of one of the
     * triangles remaining after a change. The arrays must not be modified until {@link #commit()} is called.
     *
     * @param triangles       triangles replaced by the change.
     * @param count           number of replaced triangles.
     * @param survivors       triangles remaining after the change, which must be among the replaced ones.
     * @param survivorCorners coordinates of the corners of the remaining triangles after the change, 9 values per
     *                        triangle, in their stored corner order.
     * @param numberSurvivors number of remaining triangles.
     * @return {@code true} if the change keeps all those vertices within the maximum error.
     */
    boolean test(final int[] triangles, final int count, final int[] survivors, final double[] survivorCorners,
                 final int numberSurvivors) {
        testedTriangles = triangles;
        testedCount = count;
        testedSurvivors = survivors;
        survivorCount = numberSurvivors;

        var total = 0;
        for (var i = 0; i < count; i++) {
            total += assigned[triangles[i]].length;
        }
        if (total > pendingPoints.length) {
            pendingPoints = new int[2 * total];
            pendingTargets = new int[2 * total];
        }

        pendingCount = 0;
        for (var i = 0; i < count; i++) {
            for (final var point : assigned[triangles[i]]) {
                final var target = closest(point, survivorCorners, numberSurvivors);
                if (target < 0) {
                    return false;
                }
                pendingPoints[pendingCount] = point;
                pendingTargets[pendingCount++] = target;
            }
        }
        return true;
    }

    /**
     * Reassigns the vertices as computed by the last successful call to
     * {@link #test(int[], int, int[], double[], int)}.
     */
    void commit() {
        for (var i = 0; i < testedCount; i++) {
            assigned[testedTriangles[i]] = NONE;
        }

        final var sizes = new int[survivorCount];
        for (var i = 0; i < pendingCount; i++) {
            sizes[pendingTargets[i]]++;
        }
        for (var i = 0; i < survivorCount; i++) {
            if (sizes[i] > 0) {
                assigned[testedSurvivors[i]] = new int[sizes[i]];
                sizes[i] = 0;
            }
        }
        for (var i = 0; i < pendingCount; i++) {
            final var target = pendingTargets[i];
            assigned[testedSurvivors[target]][sizes[target]++] = pendingPoints[i];
        }
    }

    /**
     * Gets the number of vertices assigned to a triangle.
     *
     * @param t triangle.
     * @return number of assigned vertices.
     */
    int assignedCount(final int t) {
        return assigned[t].length;
    }

    /**
     * Finds the closest triangle to an original vertex.
     *
     * @param point   vertex.
     * @param corners coordinates of the corners of the triangles.
     * @param count   number of triangles.
     * @return position of the closest triangle, or -1 if all are farther than the maximum error.
     */
    private int closest(final int point, final double[] corners, final int count) {
        var best = Double.POSITIVE_INFINITY;
        var result = -1;
        for (var i = 0; i < count && best > 0.0; i++) {
            final var distance = TriangleDistance.squaredDistance(points[3 * point], points[3 * point + 1],
                    points[3 * point + 2], corners, i * TriangleDistance.VALUES_PER_TRIANGLE);
            if (distance <= squaredMaximumError && distance < best) {
                best = distance;
                result = i;
            }
        }
        return result;
    }
}
