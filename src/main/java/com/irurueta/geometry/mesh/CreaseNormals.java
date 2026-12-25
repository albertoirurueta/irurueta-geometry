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

import java.util.Arrays;
import java.util.HashMap;

/**
 * Averages the normals of the vertices at the same position when the angle between them is within a crease angle, so
 * that only sharper edges keep different normals.
 * <p>
 * Vector operations are written here over primitive arrays, because this runs once per vertex of a mesh and the
 * methods of irurueta-algebra would allocate an array for every vector.
 */
final class CreaseNormals {

    /**
     * Tolerance, in radians, when comparing an angle with the crease angle.
     */
    private static final double ANGLE_TOLERANCE = 1e-12;

    /**
     * Length of a weighted sum of unit normals, relative to the sum of their weights, below which the sum is
     * considered to cancel out.
     */
    private static final double CANCELLATION_THRESHOLD = 1e-12;

    /**
     * Constructor. Prevents instantiation.
     */
    private CreaseNormals() {
    }

    /**
     * Averages normals in place.
     * <p>
     * At each position, used vertices whose normals form an angle not larger than the crease angle are joined. Joining
     * is transitive, so a chain of small angles joins normals that form a larger angle. All the vertices of a joined
     * set receive exactly the same normal: the normalized sum of their unit normals multiplied by their weights. A set
     * keeps its normals untouched when all of them are equal, or when the weighted sum cancels out (which includes all
     * weights being zero). Zero and non-finite normals join nothing and are not changed. The result does not depend on
     * the order of the vertices, other than by rounding errors.
     *
     * @param normals     coordinates x, y, z of the normal of each vertex. Modified by this method.
     * @param positionOf  for each vertex, index of the first vertex at its same position.
     * @param used        indicates the vertices to take into account. Other vertices are not changed.
     * @param weights     non-negative weight of the normal of each vertex.
     * @param creaseAngle largest angle, in radians, between two normals to be joined.
     */
    static void average(final double[] normals, final int[] positionOf, final boolean[] used, final double[] weights,
                        final double creaseAngle) {
        final var vertices = positionOf.length;

        // distinct normals of each position, so that repeated normals are compared only once
        final var distinctOf = new int[vertices];
        Arrays.fill(distinctOf, -1);
        final var ids = new HashMap<NormalKey, Integer>();
        final var units = new double[3 * vertices];
        final var distinctWeights = new double[vertices];
        final var heads = new int[vertices];
        Arrays.fill(heads, -1);
        final var nexts = new int[vertices];
        final var unit = new double[3];
        var count = 0;
        for (var i = 0; i < vertices; i++) {
            if (!used[i]) {
                continue;
            }
            System.arraycopy(normals, 3 * i, unit, 0, 3);
            if (normalize(unit) == 0.0) {
                continue;
            }
            final var position = positionOf[i];
            // adding 0.0 turns -0.0 into 0.0
            final var key = new NormalKey(position, normals[3 * i] + 0.0, normals[3 * i + 1] + 0.0,
                    normals[3 * i + 2] + 0.0);
            final var previous = ids.putIfAbsent(key, count);
            if (previous == null) {
                System.arraycopy(unit, 0, units, 3 * count, 3);
                nexts[count] = heads[position];
                heads[position] = count++;
            }
            distinctOf[i] = previous != null ? previous : count - 1;
            distinctWeights[distinctOf[i]] += weights[i];
        }

        final var parents = join(units, heads, nexts, count, creaseAngle);

        final var sums = new double[3 * count];
        final var totals = new double[count];
        final var sizes = new int[count];
        for (var d = 0; d < count; d++) {
            final var root = find(parents, d);
            for (var k = 0; k < 3; k++) {
                sums[3 * root + k] += distinctWeights[d] * units[3 * d + k];
            }
            totals[root] += distinctWeights[d];
            sizes[root]++;
        }

        // only sets of different normals whose sum does not cancel out are changed
        final var averaged = new boolean[count];
        for (var root = 0; root < count; root++) {
            if (sizes[root] > 1) {
                System.arraycopy(sums, 3 * root, unit, 0, 3);
                averaged[root] = normalize(unit) > CANCELLATION_THRESHOLD * totals[root];
                System.arraycopy(unit, 0, sums, 3 * root, 3);
            }
        }

        for (var i = 0; i < vertices; i++) {
            if (distinctOf[i] >= 0) {
                final var root = find(parents, distinctOf[i]);
                if (averaged[root]) {
                    System.arraycopy(sums, 3 * root, normals, 3 * i, 3);
                }
            }
        }
    }

    /**
     * Joins the distinct normals of each position that are within the crease angle.
     *
     * @param units       coordinates of the distinct unit normals.
     * @param heads       first distinct normal of each position, or -1.
     * @param nexts       next distinct normal at the same position, or -1.
     * @param count       number of distinct normals.
     * @param creaseAngle largest angle between two normals to be joined.
     * @return union-find parents of the distinct normals.
     */
    private static int[] join(final double[] units, final int[] heads, final int[] nexts, final int count,
                              final double creaseAngle) {
        final var parents = new int[count];
        for (var d = 0; d < count; d++) {
            parents[d] = d;
        }

        final var limit = creaseAngle + ANGLE_TOLERANCE;
        for (final var head : heads) {
            for (var first = head; first >= 0; first = nexts[first]) {
                for (var second = nexts[first]; second >= 0; second = nexts[second]) {
                    final var firstRoot = find(parents, first);
                    final var secondRoot = find(parents, second);
                    if (firstRoot != secondRoot && angle(units, first, second) <= limit) {
                        parents[secondRoot] = firstRoot;
                    }
                }
            }
        }
        return parents;
    }

    /**
     * Finds the root of the set of an element, halving the path to it.
     *
     * @param parents union-find parents.
     * @param element element to search.
     * @return root of the set containing the element.
     */
    private static int find(final int[] parents, final int element) {
        var current = element;
        while (parents[current] != current) {
            parents[current] = parents[parents[current]];
            current = parents[current];
        }
        return current;
    }

    /**
     * Computes the angle between two unit vectors. The arc tangent is used because the arc cosine is not precise for
     * small angles.
     *
     * @param units  coordinates of the unit vectors.
     * @param first  index of the first vector.
     * @param second index of the second vector.
     * @return angle in radians, between 0 and PI.
     */
    private static double angle(final double[] units, final int first, final int second) {
        final var ax = units[3 * first];
        final var ay = units[3 * first + 1];
        final var az = units[3 * first + 2];
        final var bx = units[3 * second];
        final var by = units[3 * second + 1];
        final var bz = units[3 * second + 2];

        final var cx = ay * bz - az * by;
        final var cy = az * bx - ax * bz;
        final var cz = ax * by - ay * bx;
        return Math.atan2(Math.sqrt(cx * cx + cy * cy + cz * cz), ax * bx + ay * by + az * bz);
    }

    /**
     * Normalizes a vector in place. Components are first divided by the largest one, so that very large or very small
     * vectors neither overflow nor underflow.
     *
     * @param vector vector of 3 components. Not modified if it is zero or not finite.
     * @return length of the vector before normalizing it, or 0 if it is zero or not finite.
     */
    private static double normalize(final double[] vector) {
        final var max = Math.max(Math.abs(vector[0]), Math.max(Math.abs(vector[1]), Math.abs(vector[2])));
        // false for NaN too
        if (!(max > 0.0 && max < Double.POSITIVE_INFINITY)) {
            return 0.0;
        }

        final var x = vector[0] / max;
        final var y = vector[1] / max;
        final var z = vector[2] / max;
        final var length = Math.sqrt(x * x + y * y + z * z);
        vector[0] = x / length;
        vector[1] = y / length;
        vector[2] = z / length;
        return max * length;
    }

    /**
     * A normal at a position, used to find repeated normals.
     *
     * @param position index of the first vertex at the position.
     * @param x        x coordinate of the normal.
     * @param y        y coordinate of the normal.
     * @param z        z coordinate of the normal.
     */
    private record NormalKey(int position, double x, double y, double z) {
    }
}
