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

import com.irurueta.sorting.Sorter;

import java.util.Arrays;

/**
 * Measures the distance from points to the surface made of the solid triangles of a mesh.
 * <p>
 * Triangles are kept in a bounding volume tree, so that each point is only compared with the triangles close to it.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be used from a single thread for performance reasons.
 */
final class MeshSurfaceDistance {

    /**
     * Maximum number of triangles in a leaf of the tree.
     */
    private static final int LEAF_SIZE = 4;

    /**
     * Number of values stored for the bounding box of each node: minimum and maximum corners.
     */
    private static final int VALUES_PER_BOX = 6;

    /**
     * Margin added to bounding boxes, relative to the largest absolute coordinate, so that rounding errors never
     * discard the closest triangle.
     */
    private static final double BOX_MARGIN = 1e-12;

    /**
     * Maximum number of pending nodes during a query. The tree is balanced, so its depth is below this value.
     */
    private static final int STACK_SIZE = 64;

    /**
     * Coordinates of the corners of the triangles, 9 values per triangle, in the order of the leaves of the tree.
     */
    private final double[] corners;

    /**
     * Bounding boxes of the nodes.
     */
    private final double[] boxes;

    /**
     * First triangle of each leaf node.
     */
    private final int[] starts;

    /**
     * Number of triangles of each leaf node, or zero for internal nodes.
     */
    private final int[] counts;

    /**
     * Second child of each internal node. The first child is the node following its parent.
     */
    private final int[] rightChildren;

    /**
     * Number of nodes of the tree.
     */
    private int numberOfNodes;

    /**
     * Constructor. Builds the tree over the provided triangles.
     *
     * @param coordinates coordinates x, y, z of the vertices.
     * @param indices     vertex indices, three per triangle.
     */
    MeshSurfaceDistance(final double[] coordinates, final int[] indices) {
        final var triangles = indices.length / 3;
        final var maximumNodes = Math.max(1, 2 * triangles);
        boxes = new double[maximumNodes * VALUES_PER_BOX];
        starts = new int[maximumNodes];
        counts = new int[maximumNodes];
        rightChildren = new int[maximumNodes];
        corners = new double[triangles * TriangleDistance.VALUES_PER_TRIANGLE];

        if (triangles == 0) {
            return;
        }

        var scale = 0.0;
        final var unsorted = new double[corners.length];
        for (var i = 0; i < indices.length; i++) {
            for (var axis = 0; axis < 3; axis++) {
                final var value = coordinates[3 * indices[i] + axis];
                unsorted[3 * i + axis] = value;
                scale = Math.max(scale, Math.abs(value));
            }
        }

        final var order = new int[triangles];
        final var centroids = new double[triangles * 3];
        for (var t = 0; t < triangles; t++) {
            order[t] = t;
            final var offset = t * TriangleDistance.VALUES_PER_TRIANGLE;
            for (var axis = 0; axis < 3; axis++) {
                // three times the centroid, which sorts in the same way
                centroids[3 * t + axis] = unsorted[offset + axis] + unsorted[offset + 3 + axis]
                        + unsorted[offset + 6 + axis];
            }
        }

        build(unsorted, centroids, order, 0, triangles, BOX_MARGIN * scale, Sorter.<Object>create());

        for (var t = 0; t < triangles; t++) {
            System.arraycopy(unsorted, order[t] * TriangleDistance.VALUES_PER_TRIANGLE, corners,
                    t * TriangleDistance.VALUES_PER_TRIANGLE, TriangleDistance.VALUES_PER_TRIANGLE);
        }
    }

    /**
     * Computes the maximum and mean distance from a set of points to the surface.
     *
     * @param points coordinates x, y, z of the points.
     * @return maximum and mean distances. Both are zero if there are no points, and positive infinity if there are
     * points but no triangles.
     */
    Distances measure(final double[] points) {
        final var n = points.length / 3;
        if (n == 0) {
            return new Distances(0.0, 0.0);
        }

        var maximum = 0.0;
        var sum = 0.0;
        for (var i = 0; i < n; i++) {
            final var distance = Math.sqrt(squaredDistance(points[3 * i], points[3 * i + 1], points[3 * i + 2]));
            maximum = Math.max(maximum, distance);
            sum += distance;
        }
        return new Distances(maximum, sum / n);
    }

    /**
     * Computes the squared distance from a point to the surface.
     *
     * @param x x coordinate of the point.
     * @param y y coordinate of the point.
     * @param z z coordinate of the point.
     * @return squared distance to the closest triangle, or positive infinity if there are no triangles.
     */
    double squaredDistance(final double x, final double y, final double z) {
        var best = Double.POSITIVE_INFINITY;
        if (numberOfNodes == 0) {
            return best;
        }

        final var stack = new int[STACK_SIZE];
        var size = 1;
        while (size > 0) {
            final var node = stack[--size];
            if (squaredDistanceToBox(node, x, y, z) >= best) {
                continue;
            }

            if (counts[node] > 0) {
                final var end = starts[node] + counts[node];
                for (var t = starts[node]; t < end; t++) {
                    best = Math.min(best, TriangleDistance.squaredDistance(x, y, z, corners,
                            t * TriangleDistance.VALUES_PER_TRIANGLE));
                }
            } else {
                // the closest child is pushed last, so that it is visited first
                final var left = node + 1;
                final var right = rightChildren[node];
                final var leftIsCloser = squaredDistanceToBox(left, x, y, z) <= squaredDistanceToBox(right, x, y, z);
                stack[size++] = leftIsCloser ? right : left;
                stack[size++] = leftIsCloser ? left : right;
            }
        }
        return best;
    }

    /**
     * Builds the node containing a range of triangles, and its descendants.
     *
     * @param unsorted  corners of the triangles in their original order.
     * @param centroids centroids of the triangles.
     * @param order     triangle indices, which are reordered within the range.
     * @param from      start of the range (inclusive).
     * @param to        end of the range (exclusive).
     * @param margin    margin added to the bounding box.
     * @param sorter    sorter used to find medians.
     */
    private void build(final double[] unsorted, final double[] centroids, final int[] order, final int from,
                       final int to, final double margin, final Sorter<Object> sorter) {
        final var node = numberOfNodes++;
        final var box = node * VALUES_PER_BOX;
        final var centroidMinimum = new double[3];
        final var centroidMaximum = new double[3];
        Arrays.fill(centroidMinimum, Double.POSITIVE_INFINITY);
        Arrays.fill(centroidMaximum, Double.NEGATIVE_INFINITY);
        for (var axis = 0; axis < 3; axis++) {
            boxes[box + axis] = Double.POSITIVE_INFINITY;
            boxes[box + 3 + axis] = Double.NEGATIVE_INFINITY;
        }

        for (var i = from; i < to; i++) {
            final var t = order[i];
            for (var axis = 0; axis < 3; axis++) {
                for (var corner = 0; corner < 3; corner++) {
                    final var value = unsorted[t * TriangleDistance.VALUES_PER_TRIANGLE + 3 * corner + axis];
                    boxes[box + axis] = Math.min(boxes[box + axis], value - margin);
                    boxes[box + 3 + axis] = Math.max(boxes[box + 3 + axis], value + margin);
                }
                centroidMinimum[axis] = Math.min(centroidMinimum[axis], centroids[3 * t + axis]);
                centroidMaximum[axis] = Math.max(centroidMaximum[axis], centroids[3 * t + axis]);
            }
        }

        final var count = to - from;
        if (count <= LEAF_SIZE) {
            starts[node] = from;
            counts[node] = count;
            return;
        }

        var longest = 0;
        for (var axis = 1; axis < 3; axis++) {
            if (centroidMaximum[axis] - centroidMinimum[axis]
                    > centroidMaximum[longest] - centroidMinimum[longest]) {
                longest = axis;
            }
        }

        final var middle = count / 2;
        splitAtMedian(centroids, longest, order, from, to, middle, sorter);

        build(unsorted, centroids, order, from, from + middle, margin, sorter);
        rightChildren[node] = numberOfNodes;
        build(unsorted, centroids, order, from + middle, to, margin, sorter);
    }

    /**
     * Reorders a range of triangles so that those before the middle position have centroids not greater, along an
     * axis, than those from the middle position on.
     *
     * @param centroids centroids of the triangles.
     * @param axis      axis being split.
     * @param order     triangle indices, which are reordered within the range.
     * @param from      start of the range (inclusive).
     * @param to        end of the range (exclusive).
     * @param middle    number of triangles of the first half.
     * @param sorter    sorter used to find the median.
     */
    private static void splitAtMedian(final double[] centroids, final int axis, final int[] order, final int from,
                                      final int to, final int middle, final Sorter<Object> sorter) {
        final var keys = new double[to - from];
        for (var i = from; i < to; i++) {
            keys[i - from] = centroids[3 * order[i] + axis];
        }
        final var median = sorter.select(middle, keys);

        // three way partition around the median: lower values, equal values and greater values
        var lower = from;
        var current = from;
        var greater = to;
        while (current < greater) {
            final var t = order[current];
            final var value = centroids[3 * t + axis];
            if (value < median) {
                order[current++] = order[lower];
                order[lower++] = t;
            } else if (value > median) {
                order[current] = order[--greater];
                order[greater] = t;
            } else {
                current++;
            }
        }
    }

    /**
     * Computes the squared distance from a point to the bounding box of a node.
     *
     * @param node node index.
     * @param x    x coordinate of the point.
     * @param y    y coordinate of the point.
     * @param z    z coordinate of the point.
     * @return squared distance to the box, zero if the point is inside.
     */
    private double squaredDistanceToBox(final int node, final double x, final double y, final double z) {
        final var box = node * VALUES_PER_BOX;
        final var dx = Math.max(0.0, Math.max(boxes[box] - x, x - boxes[box + 3]));
        final var dy = Math.max(0.0, Math.max(boxes[box + 1] - y, y - boxes[box + 4]));
        final var dz = Math.max(0.0, Math.max(boxes[box + 2] - z, z - boxes[box + 5]));
        return dx * dx + dy * dy + dz * dz;
    }

    /**
     * Distances from a set of points to a surface.
     *
     * @param maximum maximum distance.
     * @param mean    mean distance.
     */
    record Distances(double maximum, double mean) {
    }
}
