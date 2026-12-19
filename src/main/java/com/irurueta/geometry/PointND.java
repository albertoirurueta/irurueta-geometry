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

import java.util.Arrays;
import java.util.Collection;
import java.util.stream.IntStream;

/**
 * Abstract class defining the base interface of points in a Euclidean space of any number of dimensions
 * {@code d >= 1} (e.g. feature vectors, colour spaces or pose parameters).
 * <p>
 * Unlike {@link Point2D} and {@link Point3D}, N-dimensional points are only represented in inhomogeneous
 * coordinates (see {@link InhomogeneousPointND}). Every concrete operation of this class is written only in
 * terms of {@link #getDimensions()} and {@link #getInhomogeneousCoordinate(int)}, and any operation involving
 * two points requires both of them to have the same number of dimensions.
 * <p>
 * N-dimensional points are used by {@code BoxND} and {@code KDTreeND}, as explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/boxes-kdtrees.html">Boxes
 * and KD-Trees</a>.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 */
public abstract class PointND implements Point<PointND> {

    /**
     * Defines the threshold used when comparing two values.
     */
    public static final double DEFAULT_COMPARISON_THRESHOLD = 1e-10;

    /**
     * Constant defining minimum threshold.
     */
    public static final double MIN_THRESHOLD = 0.0;

    /**
     * Prefix used by {@link #toString()}.
     */
    private static final String TO_STRING_PREFIX = "PointND";

    /**
     * Error message used when a collection of points is null or empty.
     */
    private static final String EMPTY_POINTS_MESSAGE = "points must be a non-empty collection";

    /**
     * Constructor of this class.
     */
    protected PointND() {
    }

    /**
     * Creates an N-dimensional point having provided inhomogeneous coordinates.
     *
     * @param coordinates inhomogeneous coordinates of the point. Provided array is copied.
     * @return created point.
     * @throws IllegalArgumentException if provided coordinates are null or empty.
     */
    public static PointND create(final double... coordinates) {
        return new InhomogeneousPointND(coordinates);
    }

    /**
     * Creates an N-dimensional point located at the origin and having provided number of dimensions.
     *
     * @param dimensions number of dimensions.
     * @return created point.
     * @throws IllegalArgumentException if provided number of dimensions is less than 1.
     */
    public static PointND create(final int dimensions) {
        return new InhomogeneousPointND(dimensions);
    }

    /**
     * Computes the centroid of provided collection of points by computing the mean of their inhomogeneous
     * coordinates, and stores the result into provided instance.
     *
     * @param points collection of points to compute centroid from.
     * @param result instance where computed centroid will be stored.
     * @throws IllegalArgumentException if provided collection is null or empty, contains null points, contains
     *                                  points having different number of dimensions, or if result is null or
     *                                  has a different number of dimensions than provided points.
     */
    public static void centroid(final Collection<? extends PointND> points, final PointND result) {
        if (points == null || points.isEmpty()) {
            throw new IllegalArgumentException(EMPTY_POINTS_MESSAGE);
        }
        if (result == null) {
            throw new IllegalArgumentException("result must not be null");
        }

        final var dimensions = commonDimensions(points);
        final var sum = new double[dimensions];
        for (final var point : points) {
            for (var i = 0; i < dimensions; i++) {
                sum[i] += point.getInhomogeneousCoordinate(i);
            }
        }

        final var n = points.size();
        for (var i = 0; i < dimensions; i++) {
            sum[i] /= n;
        }
        result.setCoordinates(sum);
    }

    /**
     * Computes the centroid of provided collection of points by computing the mean of their inhomogeneous
     * coordinates.
     *
     * @param points collection of points to compute centroid from.
     * @return computed centroid.
     * @throws IllegalArgumentException if provided collection is null or empty, contains null points or contains
     *                                  points having different number of dimensions.
     */
    public static PointND centroid(final Collection<? extends PointND> points) {
        if (points == null || points.isEmpty()) {
            throw new IllegalArgumentException(EMPTY_POINTS_MESSAGE);
        }
        final var result = create(commonDimensions(points));
        centroid(points, result);
        return result;
    }

    /**
     * Returns the inhomogeneous coordinates of this point as a new array.
     *
     * @return array containing the inhomogeneous coordinates of this point.
     */
    public abstract double[] asArray();

    /**
     * Stores the inhomogeneous coordinates of this point into provided array.
     *
     * @param result array where coordinates will be stored. Its length must be equal to the number of dimensions.
     * @throws IllegalArgumentException if provided array length is not equal to the number of dimensions.
     */
    public abstract void asArray(double[] result);

    /**
     * Sets the inhomogeneous coordinates of this point.
     *
     * @param v inhomogeneous coordinates to be set. Its length must be equal to the number of dimensions.
     * @throws IllegalArgumentException if provided array is null or its length is not equal to the number of
     *                                  dimensions.
     */
    public abstract void setCoordinates(double... v);

    /**
     * Sets the coordinates of this point from provided point.
     *
     * @param point point to copy coordinates from.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    public abstract void setCoordinates(PointND point);

    /**
     * Determines whether this point is equal to provided one up to provided threshold on each coordinate.
     * Points having different number of dimensions are never equal.
     *
     * @param point     point to compare.
     * @param threshold maximum allowed absolute difference on each coordinate.
     * @return true if both points are considered to be equal, false otherwise.
     * @throws IllegalArgumentException if threshold is negative.
     */
    public abstract boolean equals(PointND point, double threshold);

    /**
     * Determines whether this point is equal to provided one up to {@link #DEFAULT_COMPARISON_THRESHOLD}.
     *
     * @param point point to compare.
     * @return true if both points are considered to be equal, false otherwise.
     */
    public boolean equals(final PointND point) {
        return equals(point, DEFAULT_COMPARISON_THRESHOLD);
    }

    /**
     * Determines whether this point is equal to provided object.
     *
     * @param obj object to compare.
     * @return true if provided object is an N-dimensional point equal to this one up to
     * {@link #DEFAULT_COMPARISON_THRESHOLD}, false otherwise.
     */
    @Override
    public boolean equals(final Object obj) {
        return obj == this || (obj instanceof PointND point && equals(point));
    }

    /**
     * Returns hash code value.
     * Negative zero coordinates are hashed as positive zero, since both compare equal. Notice that
     * {@link #equals(Object)} compares coordinates up to {@link #DEFAULT_COMPARISON_THRESHOLD}, so points that differ
     * by less than that threshold are equal but might have different hash codes: avoid using points whose
     * coordinates are not exactly equal as keys of hash-based collections.
     *
     * @return hash code value.
     */
    @Override
    public int hashCode() {
        final var dimensions = getDimensions();
        var result = 1;
        for (var i = 0; i < dimensions; i++) {
            // adding 0.0 turns -0.0 into 0.0
            result = 31 * result + Double.hashCode(getInhomogeneousCoordinate(i) + 0.0);
        }
        return result;
    }

    /**
     * Returns a textual representation of this point, e.g. {@code PointND[1.0, 2.0, 3.0]}.
     *
     * @return textual representation of this point.
     */
    @Override
    public String toString() {
        return TO_STRING_PREFIX + Arrays.toString(asArray());
    }

    /**
     * Copies the state of this point into provided point. It is equivalent to {@code result.copyFrom(this)}.
     *
     * @param result point where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same concrete class as this point
     *                                  ({@code result} is left unmodified).
     */
    @Override
    public void copyTo(final PointND result) {
        result.copyFrom(this);
    }

    /**
     * Returns Euclidean distance between this point and provided point.
     *
     * @param point point to compare.
     * @return Euclidean distance between this point and provided point.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    @Override
    public double distanceTo(final PointND point) {
        return Math.sqrt(sqrDistanceTo(point));
    }

    /**
     * Returns squared Euclidean distance between this point and provided point.
     *
     * @param point point to compare.
     * @return squared Euclidean distance between this point and provided point.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    @Override
    public double sqrDistanceTo(final PointND point) {
        checkSameDimensions(point);
        var result = 0.0;
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            final var diff = getInhomogeneousCoordinate(i) - point.getInhomogeneousCoordinate(i);
            result += diff * diff;
        }
        return result;
    }

    /**
     * Indicates whether every coordinate of this point is finite (neither NaN nor infinite).
     *
     * @return true if every coordinate is finite, false otherwise.
     */
    public boolean isFinite() {
        return IntStream.range(0, getDimensions()).allMatch(i -> Double.isFinite(getInhomogeneousCoordinate(i)));
    }

    /**
     * Computes the dot product of the inhomogeneous coordinates of this point and provided point.
     *
     * @param point point to compute dot product with.
     * @return dot product.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    public double dotProduct(final PointND point) {
        checkSameDimensions(point);
        var result = 0.0;
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            result += getInhomogeneousCoordinate(i) * point.getInhomogeneousCoordinate(i);
        }
        return result;
    }

    /**
     * Adds provided point to this point (coordinate-wise) and stores the result into provided instance.
     * Result may be this same instance or provided point.
     *
     * @param point  point to be added.
     * @param result instance where result will be stored.
     * @throws IllegalArgumentException if provided point or result are null or have a different number of
     *                                  dimensions.
     */
    public void add(final PointND point, final PointND result) {
        checkSameDimensions(point);
        checkSameDimensions(result);
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            result.setInhomogeneousCoordinate(i,
                    getInhomogeneousCoordinate(i) + point.getInhomogeneousCoordinate(i));
        }
    }

    /**
     * Adds provided point to this point (coordinate-wise) and returns the result as a new instance.
     *
     * @param point point to be added.
     * @return a new point containing the result.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    public PointND addAndReturnNew(final PointND point) {
        final var result = create(getDimensions());
        add(point, result);
        return result;
    }

    /**
     * Subtracts provided point from this point (coordinate-wise) and stores the result into provided instance.
     * Result may be this same instance or provided point.
     *
     * @param point  point to be subtracted.
     * @param result instance where result will be stored.
     * @throws IllegalArgumentException if provided point or result are null or have a different number of
     *                                  dimensions.
     */
    public void subtract(final PointND point, final PointND result) {
        checkSameDimensions(point);
        checkSameDimensions(result);
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            result.setInhomogeneousCoordinate(i,
                    getInhomogeneousCoordinate(i) - point.getInhomogeneousCoordinate(i));
        }
    }

    /**
     * Subtracts provided point from this point (coordinate-wise) and returns the result as a new instance.
     *
     * @param point point to be subtracted.
     * @return a new point containing the result.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    public PointND subtractAndReturnNew(final PointND point) {
        final var result = create(getDimensions());
        subtract(point, result);
        return result;
    }

    /**
     * Multiplies every coordinate of this point by provided factor and stores the result into provided instance.
     * Result may be this same instance.
     *
     * @param factor scale factor.
     * @param result instance where result will be stored.
     * @throws IllegalArgumentException if result is null or has a different number of dimensions.
     */
    public void scale(final double factor, final PointND result) {
        checkSameDimensions(result);
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            result.setInhomogeneousCoordinate(i, factor * getInhomogeneousCoordinate(i));
        }
    }

    /**
     * Multiplies every coordinate of this point by provided factor and returns the result as a new instance.
     *
     * @param factor scale factor.
     * @return a new point containing the result.
     */
    public PointND scaleAndReturnNew(final double factor) {
        final var result = create(getDimensions());
        scale(factor, result);
        return result;
    }

    /**
     * Returns the number of dimensions shared by all provided points.
     *
     * @param points non-empty collection of points.
     * @return common number of dimensions.
     * @throws IllegalArgumentException if any point is null or points have different number of dimensions.
     */
    private static int commonDimensions(final Collection<? extends PointND> points) {
        var dimensions = -1;
        for (final var point : points) {
            if (point == null) {
                throw new IllegalArgumentException("points must not contain null elements");
            }
            if (dimensions < 0) {
                dimensions = point.getDimensions();
            } else if (point.getDimensions() != dimensions) {
                throw new IllegalArgumentException("all points must have the same number of dimensions");
            }
        }
        return dimensions;
    }

    /**
     * Checks that provided point is not null and has the same number of dimensions as this point.
     *
     * @param point point to be checked.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    private void checkSameDimensions(final PointND point) {
        if (point == null) {
            throw new IllegalArgumentException("point must not be null");
        }
        if (point.getDimensions() != getDimensions()) {
            throw new IllegalArgumentException("point dimensions " + point.getDimensions()
                    + " differ from expected dimensions " + getDimensions());
        }
    }
}
