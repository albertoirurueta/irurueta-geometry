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
import java.util.LinkedHashMap;
import java.util.List;
import java.util.function.Function;

/**
 * Computes the default alpha value used by alpha shape triangulators when none has been configured.
 * <p>
 * The value is {@link #FACTOR} times the mean distance from each distinct point to its nearest neighbour, which
 * is computed using a k-d tree. The result only depends on the geometry of the points, hence it is deterministic.
 * <p>
 * Instances of this class cannot be created and its methods are stateless.
 */
final class AutomaticAlpha {

    /**
     * Factor multiplying the mean nearest-neighbour distance to obtain alpha. A value of 3 is large enough so that
     * the circumradius of the Delaunay simplices of regularly sampled surfaces and volumes is not discarded, while
     * still removing the long simplices spanning concavities and gaps.
     */
    static final double FACTOR = 3.0;

    /**
     * Minimum number of distinct points required to compute alpha.
     */
    private static final int MIN_POINTS = KDTree.MIN_PTS;

    /**
     * Constructor.
     */
    private AutomaticAlpha() {
    }

    /**
     * Computes the automatic alpha for a list of 2D points.
     *
     * @param points points to compute alpha for.
     * @return alpha value.
     * @throws TriangulatorException if fewer than 3 distinct finite points are provided.
     */
    static double forPoints2D(final List<Point2D> points) throws TriangulatorException {
        return compute(points, KDTree2D::new, 2);
    }

    /**
     * Computes the automatic alpha for a list of 3D points.
     *
     * @param points points to compute alpha for.
     * @return alpha value.
     * @throws TriangulatorException if fewer than 3 distinct finite points are provided.
     */
    static double forPoints3D(final List<Point3D> points) throws TriangulatorException {
        return compute(points, KDTree3D::new, 3);
    }

    /**
     * Computes the automatic alpha for a list of points, which is proportional to the average distance between each
     * distinct point and its nearest neighbour.
     *
     * @param points      points to compute alpha for.
     * @param treeFactory creates the k-D tree used to find the nearest neighbour of each point.
     * @param dimensions  number of inhomogeneous coordinates of each point.
     * @param <P>         type of points.
     * @return alpha value.
     * @throws TriangulatorException if points are null, any coordinate is not finite, there are not enough distinct
     *                               points or a valid alpha cannot be computed.
     */
    private static <P extends Point<P>> double compute(
            final List<P> points, final Function<List<P>, KDTree<P>> treeFactory, final int dimensions)
            throws TriangulatorException {
        if (points == null) {
            throw new TriangulatorException("points must not be null");
        }

        final var distinct = new LinkedHashMap<List<Double>, P>();
        for (final var point : points) {
            final var key = new ArrayList<Double>(dimensions);
            for (var i = 0; i < dimensions; i++) {
                final var value = point.getInhomogeneousCoordinate(i);
                if (!Double.isFinite(value)) {
                    throw new TriangulatorException("points must have finite coordinates");
                }
                // adding 0.0 turns -0.0 into 0.0 so both are considered the same coordinate
                key.add(value + 0.0);
            }
            distinct.putIfAbsent(key, point);
        }
        if (distinct.size() < MIN_POINTS) {
            throw new TriangulatorException("at least " + MIN_POINTS + " distinct points are required");
        }

        final var tree = treeFactory.apply(new ArrayList<>(distinct.values()));
        final var nn = new int[1];
        final var dn = new double[1];
        var sum = 0.0;
        final var n = distinct.size();
        for (var i = 0; i < n; i++) {
            tree.nNearest(i, nn, dn, 1);
            sum += dn[0];
        }
        final var alpha = FACTOR * sum / n;
        if (!Double.isFinite(alpha) || alpha <= 0.0) {
            throw new TriangulatorException("unable to compute a valid alpha from the points");
        }
        return alpha;
    }
}
