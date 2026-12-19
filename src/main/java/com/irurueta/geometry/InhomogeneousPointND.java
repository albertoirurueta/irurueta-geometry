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

/**
 * N-dimensional point represented by its inhomogeneous coordinates, for any number of dimensions {@code d >= 1}.
 * The number of dimensions is fixed at construction time.
 * <p>
 * N-dimensional points are used by {@code BoxND} and {@code KDTreeND}, as explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/boxes-kdtrees.html">Boxes
 * and KD-Trees</a>.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 */
public class InhomogeneousPointND extends PointND {

    /**
     * Error message used when a provided point is null.
     */
    private static final String NULL_POINT_MESSAGE = "point must not be null";

    /**
     * Inhomogeneous coordinates of this point. Its length is the number of dimensions.
     */
    private final double[] coordinates;

    /**
     * Constructor.
     *
     * @param coordinates inhomogeneous coordinates of the point. Provided array is copied.
     * @throws IllegalArgumentException if provided coordinates are null or empty.
     */
    public InhomogeneousPointND(final double... coordinates) {
        if (coordinates == null || coordinates.length == 0) {
            throw new IllegalArgumentException("coordinates must be a non-empty array");
        }
        this.coordinates = Arrays.copyOf(coordinates, coordinates.length);
    }

    /**
     * Constructor creating a point located at the origin.
     *
     * @param dimensions number of dimensions.
     * @throws IllegalArgumentException if provided number of dimensions is less than 1.
     */
    public InhomogeneousPointND(final int dimensions) {
        if (dimensions < 1) {
            throw new IllegalArgumentException("dimensions must be at least 1");
        }
        coordinates = new double[dimensions];
    }

    /**
     * Copy constructor.
     *
     * @param point point to copy coordinates from.
     * @throws IllegalArgumentException if provided point is null.
     */
    public InhomogeneousPointND(final PointND point) {
        if (point == null) {
            throw new IllegalArgumentException(NULL_POINT_MESSAGE);
        }
        coordinates = point.asArray();
    }

    /**
     * Constructor copying the inhomogeneous coordinates of any other kind of point (e.g. a {@link Point2D} or
     * a {@link Point3D}).
     *
     * @param point point to copy inhomogeneous coordinates from.
     * @throws IllegalArgumentException if provided point is null or has less than 1 dimension.
     */
    public InhomogeneousPointND(final Point<?> point) {
        if (point == null) {
            throw new IllegalArgumentException(NULL_POINT_MESSAGE);
        }
        final var dimensions = point.getDimensions();
        if (dimensions < 1) {
            throw new IllegalArgumentException("point must have at least 1 dimension");
        }
        coordinates = new double[dimensions];
        for (var i = 0; i < dimensions; i++) {
            coordinates[i] = point.getInhomogeneousCoordinate(i);
        }
    }

    /**
     * Copy constructor. It makes an exact copy of provided point.
     *
     * @param point point to copy from.
     * @throws NullPointerException if provided point is {@code null}.
     */
    public InhomogeneousPointND(final InhomogeneousPointND point) {
        coordinates = point.coordinates.clone();
    }

    /**
     * Creates a deep copy of this point.
     *
     * @return a new point of the same class with the same state.
     */
    @Override
    public InhomogeneousPointND copy() {
        return new InhomogeneousPointND(this);
    }

    /**
     * Replaces the coordinates of this point with a copy of the coordinates of provided point.
     *
     * @param other point to copy from.
     * @throws NullPointerException     if provided point is {@code null}.
     * @throws IllegalArgumentException if provided point is not an instance of {@link InhomogeneousPointND} or
     *                                  has a different number of dimensions (this point is left unmodified).
     */
    @Override
    public void copyFrom(final PointND other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("other must be of the same class as this point");
        }
        final var point = (InhomogeneousPointND) other;
        if (point.coordinates.length != coordinates.length) {
            throw new IllegalArgumentException("other must have " + coordinates.length + " coordinates");
        }
        System.arraycopy(point.coordinates, 0, coordinates, 0, coordinates.length);
    }

    /**
     * Returns number of dimensions of this point.
     *
     * @return number of dimensions.
     */
    @Override
    public int getDimensions() {
        return coordinates.length;
    }

    /**
     * Gets value of inhomogeneous coordinate for provided dimension.
     *
     * @param dim dimension to retrieve coordinate for.
     * @return value of inhomogeneous coordinate.
     * @throws IllegalArgumentException if provided dimension is negative or not less than the number of
     *                                  dimensions.
     */
    @Override
    public double getInhomogeneousCoordinate(final int dim) {
        checkDimension(dim);
        return coordinates[dim];
    }

    /**
     * Sets value of inhomogeneous coordinate for provided dimension.
     *
     * @param dim   dimension to set coordinate for.
     * @param value value to be set.
     * @throws IllegalArgumentException if provided dimension is negative or not less than the number of
     *                                  dimensions.
     */
    @Override
    public void setInhomogeneousCoordinate(final int dim, final double value) {
        checkDimension(dim);
        coordinates[dim] = value;
    }

    /**
     * Returns a copy of the inhomogeneous coordinates of this point.
     *
     * @return copy of the inhomogeneous coordinates of this point.
     */
    public double[] getCoordinates() {
        return asArray();
    }

    /**
     * Sets the inhomogeneous coordinates of this point. Provided array is copied.
     *
     * @param v inhomogeneous coordinates to be set. Its length must be equal to the number of dimensions.
     * @throws IllegalArgumentException if provided array is null or its length is not equal to the number of
     *                                  dimensions.
     */
    @Override
    public void setCoordinates(final double... v) {
        if (v == null || v.length != coordinates.length) {
            throw new IllegalArgumentException("coordinates length must be " + coordinates.length);
        }
        System.arraycopy(v, 0, coordinates, 0, coordinates.length);
    }

    /**
     * Sets the coordinates of this point from provided point.
     *
     * @param point point to copy coordinates from.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions.
     */
    @Override
    public void setCoordinates(final PointND point) {
        if (point == null || point.getDimensions() != coordinates.length) {
            throw new IllegalArgumentException("point must have " + coordinates.length + " dimensions");
        }
        for (var i = 0; i < coordinates.length; i++) {
            coordinates[i] = point.getInhomogeneousCoordinate(i);
        }
    }

    /**
     * Returns the inhomogeneous coordinates of this point as a new array.
     *
     * @return array containing the inhomogeneous coordinates of this point.
     */
    @Override
    public double[] asArray() {
        return Arrays.copyOf(coordinates, coordinates.length);
    }

    /**
     * Stores the inhomogeneous coordinates of this point into provided array.
     *
     * @param result array where coordinates will be stored. Its length must be equal to the number of dimensions.
     * @throws IllegalArgumentException if provided array is null or its length is not equal to the number of
     *                                  dimensions.
     */
    @Override
    public void asArray(final double[] result) {
        if (result == null || result.length != coordinates.length) {
            throw new IllegalArgumentException("result length must be " + coordinates.length);
        }
        System.arraycopy(coordinates, 0, result, 0, coordinates.length);
    }

    /**
     * Determines whether this point is equal to provided one up to provided threshold on each coordinate.
     * Points having different number of dimensions (or a null point) are never equal.
     *
     * @param point     point to compare.
     * @param threshold maximum allowed absolute difference on each coordinate.
     * @return true if both points are considered to be equal, false otherwise.
     * @throws IllegalArgumentException if threshold is negative.
     */
    @Override
    public boolean equals(final PointND point, final double threshold) {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException("threshold must not be negative");
        }
        if (point == null || point.getDimensions() != coordinates.length) {
            return false;
        }
        for (var i = 0; i < coordinates.length; i++) {
            if (Math.abs(coordinates[i] - point.getInhomogeneousCoordinate(i)) > threshold) {
                return false;
            }
        }
        return true;
    }

    /**
     * Checks that provided dimension index is valid.
     *
     * @param dim dimension index to be checked.
     * @throws IllegalArgumentException if provided dimension is negative or not less than the number of
     *                                  dimensions.
     */
    private void checkDimension(final int dim) {
        if (dim < 0 || dim >= coordinates.length) {
            throw new IllegalArgumentException("dimension must be between 0 and " + (coordinates.length - 1));
        }
    }
}
