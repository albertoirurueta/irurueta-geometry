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

/**
 * This class defines an axis-aligned box (hyper-rectangle) in a Euclidean space of any number of dimensions
 * {@code d >= 1}.
 * A box is defined by two corners, low, containing minimum coordinate values, and high, containing maximum
 * coordinate values. Both corners must always have the same number of dimensions, and any point used to query
 * this box (distance or containment) must have that same number of dimensions too.
 * <p>
 * The distance from a point to a box is the Euclidean norm of the per-axis excess outside of the box (zero
 * inside). The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/boxes-kdtrees.html">Boxes
 * and KD-Trees</a>.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 */
public class BoxND extends Box<PointND> {

    /**
     * Low coordinate value of each axis of the default unit box centred at the origin.
     */
    private static final double DEFAULT_LO = -0.5;

    /**
     * High coordinate value of each axis of the default unit box centred at the origin.
     */
    private static final double DEFAULT_HI = 0.5;

    /**
     * Constructor creating a box centred at the origin and having unitary volume (each axis ranges from
     * {@code -0.5} to {@code 0.5}).
     *
     * @param dimensions number of dimensions.
     * @throws IllegalArgumentException if provided number of dimensions is less than 1.
     */
    public BoxND(final int dimensions) {
        super();
        lo = createFilledPoint(dimensions, DEFAULT_LO);
        hi = createFilledPoint(dimensions, DEFAULT_HI);
    }

    /**
     * Constructor. Provided points are kept by reference.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     * @throws IllegalArgumentException if any point is null or both points have a different number of
     *                                  dimensions.
     */
    public BoxND(final PointND lo, final PointND hi) {
        super(requireSameDimensions(lo, hi), hi);
    }

    /**
     * Constructor from coordinate arrays. Provided arrays are copied.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     * @throws IllegalArgumentException if any array is null or empty or both arrays have a different length.
     */
    public BoxND(final double[] lo, final double[] hi) {
        this(new InhomogeneousPointND(lo), new InhomogeneousPointND(hi));
    }

    /**
     * Copy constructor.
     *
     * @param other box to copy from.
     * @throws NullPointerException if {@code other} is {@code null}.
     */
    public BoxND(final BoxND other) {
        super();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this box.
     *
     * @return a new box with copies of the corners of this box.
     */
    @Override
    public BoxND copy() {
        return new BoxND(this);
    }

    /**
     * Returns the number of dimensions of this box.
     *
     * @return number of dimensions.
     */
    public int getDimensions() {
        return lo.getDimensions();
    }

    /**
     * Sets low coordinate values.
     *
     * @param lo low coordinate values.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions than
     *                                  the high corner.
     */
    @Override
    public void setLo(final PointND lo) {
        requireSameDimensions(lo, hi);
        super.setLo(lo);
    }

    /**
     * Sets high coordinate values.
     *
     * @param hi high coordinate values.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions than
     *                                  the low corner.
     */
    @Override
    public void setHi(final PointND hi) {
        requireSameDimensions(lo, hi);
        super.setHi(hi);
    }

    /**
     * Sets boundaries. Provided points are kept by reference.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     * @throws IllegalArgumentException if any point is null or both points have a different number of
     *                                  dimensions.
     */
    @Override
    public void setBounds(final PointND lo, final PointND hi) {
        requireSameDimensions(lo, hi);
        super.setBounds(lo, hi);
    }

    /**
     * Sets boundaries from coordinate arrays. Provided arrays are copied.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     * @throws IllegalArgumentException if any array is null or empty or both arrays have a different length.
     */
    public final void setBounds(final double[] lo, final double[] hi) {
        setBounds(new InhomogeneousPointND(lo), new InhomogeneousPointND(hi));
    }

    /**
     * Gets square distance of provided point to the boundaries of this box or zero if the point is
     * inside this box.
     *
     * @param point point to be checked.
     * @return square distance of provided point.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions than
     *                                  this box.
     */
    @Override
    public double getSqrDistance(final PointND point) {
        checkQueryPoint(point);
        return super.getSqrDistance(point);
    }

    /**
     * Indicates whether provided point is inside this box, boundaries included.
     *
     * @param point point to be checked.
     * @return true if provided point is inside this box or on its boundary, false otherwise.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions than
     *                                  this box.
     */
    public boolean contains(final PointND point) {
        checkQueryPoint(point);
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            final var value = point.getInhomogeneousCoordinate(i);
            if (value < lo.getInhomogeneousCoordinate(i) || value > hi.getInhomogeneousCoordinate(i)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Returns the volume (Lebesgue measure) of this box, computed as the product of the extent of each axis.
     * Axes whose high coordinate is smaller than their low coordinate contribute an extent of zero, so an
     * inverted or degenerate box has zero volume.
     *
     * @return volume of this box.
     */
    public double getVolume() {
        var volume = 1.0;
        final var dimensions = getDimensions();
        for (var i = 0; i < dimensions; i++) {
            volume *= Math.max(0.0, hi.getInhomogeneousCoordinate(i) - lo.getInhomogeneousCoordinate(i));
        }
        return volume;
    }

    /**
     * Creates a point having provided number of dimensions and all its coordinates equal to provided value.
     *
     * @param dimensions number of dimensions.
     * @param value      value of every coordinate.
     * @return created point.
     * @throws IllegalArgumentException if provided number of dimensions is less than 1.
     */
    private static PointND createFilledPoint(final int dimensions, final double value) {
        final var point = new InhomogeneousPointND(dimensions);
        for (var i = 0; i < dimensions; i++) {
            point.setInhomogeneousCoordinate(i, value);
        }
        return point;
    }

    /**
     * Checks that both provided corners are not null and have the same number of dimensions.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     * @return provided low coordinate values.
     * @throws IllegalArgumentException if any point is null or both points have a different number of
     *                                  dimensions.
     */
    private static PointND requireSameDimensions(final PointND lo, final PointND hi) {
        if (lo == null || hi == null) {
            throw new IllegalArgumentException("lo and hi must not be null");
        }
        if (lo.getDimensions() != hi.getDimensions()) {
            throw new IllegalArgumentException("lo dimensions " + lo.getDimensions()
                    + " differ from hi dimensions " + hi.getDimensions());
        }
        return lo;
    }

    /**
     * Checks that provided query point is not null and has the same number of dimensions as this box.
     *
     * @param point point to be checked.
     * @throws IllegalArgumentException if provided point is null or has a different number of dimensions than
     *                                  this box.
     */
    private void checkQueryPoint(final PointND point) {
        if (point == null) {
            throw new IllegalArgumentException("point must not be null");
        }
        if (point.getDimensions() != getDimensions()) {
            throw new IllegalArgumentException("point dimensions " + point.getDimensions()
                    + " differ from box dimensions " + getDimensions());
        }
    }
}
