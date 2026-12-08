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
import java.util.Collection;
import java.util.List;

/**
 * Implementation of a k-D tree for points of an arbitrary number of dimensions.
 * Once a K-D tree is built for a collection of points, it can later be used to efficiently do certain operations
 * such as point location, nearest points searches, etc.
 * <p>
 * The number of dimensions of the tree is taken from the provided points, which must all have the same number of
 * dimensions (at least 1). Query points must also have that same number of dimensions.
 * <p>
 * Beware of the curse of dimensionality: k-D trees are efficient when the number of points {@code n} is much
 * larger than {@code 2^d}, where {@code d} is the number of dimensions. When that is not the case, most boxes of
 * the tree must be visited and queries approach the cost of a brute force search.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be built and queried from a single thread for
 * performance reasons.
 * <p>
 * See KDTree for the algorithm and its references (Press et al., Numerical Recipes, 3rd ed., section 21.2,
 * and Bentley, 1975). The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/boxes-kdtrees.html">Boxes
 * and KD-Trees</a>.
 */
public class KDTreeND extends KDTree<PointND> {

    /**
     * Message of the exception thrown when no points are provided.
     */
    private static final String NO_POINTS_MESSAGE = "at least one point is required";

    /**
     * Constructor.
     *
     * @param pts collection of points to store in the tree. All points must have the same number of dimensions.
     * @throws IllegalArgumentException if provided collection is null or empty, contains null points, contains
     *                                  points with different number of dimensions, or contains fewer than
     *                                  {@link #MIN_PTS} points.
     */
    public KDTreeND(final Collection<? extends PointND> pts) {
        super(copyOf(pts), PointND.class, dimensionsOf(pts));
    }

    /**
     * Gets number of dimensions of the points stored in this k-D tree.
     *
     * @return number of dimensions.
     */
    @Override
    public int getDimensions() {
        return getStoredDimensions();
    }

    /**
     * Creates a point having the number of dimensions of this tree.
     *
     * @param value value to be set on all point coordinates.
     * @return created point.
     */
    @Override
    protected PointND createPoint(final double value) {
        final var point = new InhomogeneousPointND(getStoredDimensions());
        final var dimensions = point.getDimensions();
        for (var i = 0; i < dimensions; i++) {
            point.setInhomogeneousCoordinate(i, value);
        }
        return point;
    }

    /**
     * Copies a point.
     *
     * @param point point to be copied.
     * @return copied point.
     */
    @Override
    protected PointND copyPoint(final PointND point) {
        return new InhomogeneousPointND(point);
    }

    /**
     * Validates that a query point has the number of dimensions of this tree.
     *
     * @param pt query point to be validated.
     * @throws IllegalArgumentException if provided point is null or has a number of dimensions different from the
     *                                  one of this tree.
     */
    @Override
    protected void validateQueryPoint(final PointND pt) {
        if (pt == null) {
            throw new IllegalArgumentException("query point must not be null");
        }
        if (pt.getDimensions() != getStoredDimensions()) {
            throw new IllegalArgumentException("query point dimensions " + pt.getDimensions()
                    + " differ from tree dimensions " + getStoredDimensions());
        }
    }

    /**
     * Copies provided points into a list of {@link PointND}, so that collections of any {@link PointND} subtype
     * can be stored in the tree.
     *
     * @param pts collection of points.
     * @return list containing provided points.
     * @throws IllegalArgumentException if provided collection is null.
     */
    private static List<PointND> copyOf(final Collection<? extends PointND> pts) {
        if (pts == null) {
            throw new IllegalArgumentException(NO_POINTS_MESSAGE);
        }
        return new ArrayList<>(pts);
    }

    /**
     * Gets the common number of dimensions of provided points.
     *
     * @param pts collection of points.
     * @return common number of dimensions of provided points.
     * @throws IllegalArgumentException if provided collection is null or empty, contains null points or contains
     *                                  points with different number of dimensions.
     */
    private static int dimensionsOf(final Collection<? extends PointND> pts) {
        if (pts == null || pts.isEmpty()) {
            throw new IllegalArgumentException(NO_POINTS_MESSAGE);
        }

        var dimensions = -1;
        for (final var point : pts) {
            if (point == null) {
                throw new IllegalArgumentException("points must not be null");
            }
            if (dimensions < 0) {
                dimensions = point.getDimensions();
            } else if (point.getDimensions() != dimensions) {
                throw new IllegalArgumentException("all points must have the same number of dimensions");
            }
        }
        return dimensions;
    }
}
