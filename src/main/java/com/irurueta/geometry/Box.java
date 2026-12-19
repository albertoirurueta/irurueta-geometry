/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import java.io.Serializable;

/**
 * Abstract representation of a box for a point in an n-dimensional representation.
 * <p>
 * The distance from a point to a box is used by KDTree to prune branches during nearest neighbor searches.
 * The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/boxes-kdtrees.html">Boxes
 * and KD-Trees</a>.
 *
 * Copying a box (see {@link Copyable}) assigns copies of its corners, so the copy does not share points with the
 * source. {@code null} corners are kept as {@code null}.
 *
 * @param <P> a point implementation.
 */
public abstract class Box<P extends Point<P>> implements Serializable, Copyable<Box<P>> {

    /**
     * Low coordinate values.
     */
    protected P lo;

    /**
     * High coordinate values.
     */
    protected P hi;

    /**
     * Empty constructor.
     */
    protected Box() {
    }

    /**
     * Constructor.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     */
    protected Box(final P lo, final P hi) {
        internalSetBounds(lo, hi);
    }

    /**
     * Gets low coordinate values.
     *
     * @return low coordinate values.
     */
    public P getLo() {
        return lo;
    }

    /**
     * Sets low coordinate values.
     *
     * @param lo low coordinate values.
     */
    public void setLo(final P lo) {
        this.lo = lo;
    }

    /**
     * Gets high coordinate values.
     *
     * @return high coordinate values.
     */
    public P getHi() {
        return hi;
    }

    /**
     * Sets high coordinate values.
     *
     * @param hi high coordinate values.
     */
    public void setHi(final P hi) {
        this.hi = hi;
    }

    /**
     * Sets boundaries.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     */
    public void setBounds(final P lo, final P hi) {
        internalSetBounds(lo, hi);
    }

    /**
     * Replaces the corners of this box with copies of the corners of provided box. Corners are assigned directly,
     * without any validation, and {@code null} corners are kept as {@code null}.
     *
     * @param other box to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same concrete class as this box (this box is
     *                                  left unmodified).
     */
    @Override
    public void copyFrom(final Box<P> other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("other must be of the same class as this box");
        }
        final var otherLo = other.lo;
        final var otherHi = other.hi;
        // build all copies first, so that this box is not modified if any of them fails
        final var loCopy = otherLo != null ? otherLo.copy() : null;
        final var hiCopy = otherHi != null ? otherHi.copy() : null;
        lo = loCopy;
        hi = hiCopy;
    }

    /**
     * Copies the state of this box into provided box. It is equivalent to {@code result.copyFrom(this)}.
     *
     * @param result box where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same concrete class as this box
     *                                  ({@code result} is left unmodified).
     */
    @Override
    public void copyTo(final Box<P> result) {
        result.copyFrom(this);
    }

    /**
     * Gets square distance of provided point to the boundaries of this box or zero if the point is
     * inside this box.
     *
     * @param point point to be checked.
     * @return distance of provided point.
     */
    public double getSqrDistance(final P point) {
        final var dim = point.getDimensions();

        var dd = 0.0;
        for (var i = 0; i < dim; i++) {
            final var pointValue = point.getInhomogeneousCoordinate(i);
            final var loValue = lo.getInhomogeneousCoordinate(i);
            final var hiValue = hi.getInhomogeneousCoordinate(i);

            if (pointValue < loValue) {
                dd += sqr(pointValue - loValue);
            }
            if (pointValue > hiValue) {
                dd += sqr(pointValue - hiValue);
            }
        }
        return dd;
    }

    /**
     * Gets distance of provided point to the boundaries of this box or zero if the point is
     * inside this box.
     *
     * @param point point to be checked.
     * @return distance of provided point.
     */
    public double getDistance(final P point) {
        return Math.sqrt(getSqrDistance(point));
    }

    /**
     * Returns the squared value.
     *
     * @param value value to be squared.
     * @return squared value.
     */
    private double sqr(final double value) {
        return value * value;
    }

    /**
     * Internally sets boundaries.
     *
     * @param lo low coordinate values.
     * @param hi high coordinate values.
     */
    private void internalSetBounds(final P lo, final P hi) {
        this.lo = lo;
        this.hi = hi;
    }
}
