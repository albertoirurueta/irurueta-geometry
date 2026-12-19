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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link BoxND}.
 */
class BoxNDTest {

    /**
     * Checks that {@code copy()} returns an equal, independent box of the same class.
     */
    @Test
    void copy_whenCalled_returnsIndependentEqualBox() {
        final var box = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});

        final var result = box.copy();

        assertNotSame(box, result);
        assertSame(BoxND.class, result.getClass());
        assertEquals(box.getLo(), result.getLo());
        assertEquals(box.getHi(), result.getHi());
        assertNotSame(box.getLo(), result.getLo());
        assertNotSame(box.getHi(), result.getHi());

        // independence in both directions
        result.getLo().setInhomogeneousCoordinate(0, 1234.5);
        assertNotEquals(1234.5, box.getLo().getInhomogeneousCoordinate(0));
        box.getHi().setInhomogeneousCoordinate(0, -4321.5);
        assertNotEquals(-4321.5, result.getHi().getInhomogeneousCoordinate(0));
    }

    /**
     * Checks that the copy constructor gives the same result as {@code copy()}.
     */
    @Test
    void constructor_whenCopyingBox_copiesCorners() {
        final var box = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});

        final var result = new BoxND(box);

        assertEquals(box.getLo(), result.getLo());
        assertEquals(box.getHi(), result.getHi());
        assertNotSame(box.getLo(), result.getLo());
        assertNotSame(box.getHi(), result.getHi());
        assertThrows(NullPointerException.class, () -> new BoxND((BoxND) null));
    }

    /**
     * Checks that {@code copyFrom} and {@code copyTo} replace the corners without modifying the previous ones.
     */
    @Test
    void copyFromAndCopyTo_whenSameClass_replaceCornersWithoutModifyingPreviousOnes() {
        final var source = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});
        final var destination = new BoxND(new double[]{-5.0, -6.0, -7.0}, new double[]{8.0, 9.0, 10.0});
        final var previousLo = destination.getLo();
        final var previousHi = destination.getHi();
        final var previousLoCopy = previousLo.copy();
        final var previousHiCopy = previousHi.copy();

        destination.copyFrom(source);

        assertEquals(source.getLo(), destination.getLo());
        assertEquals(source.getHi(), destination.getHi());
        assertNotSame(source.getLo(), destination.getLo());
        assertNotSame(source.getHi(), destination.getHi());
        assertEquals(previousLoCopy, previousLo);
        assertEquals(previousHiCopy, previousHi);

        final var other = new BoxND(new double[]{-5.0, -6.0, -7.0}, new double[]{8.0, 9.0, 10.0});
        source.copyTo(other);

        assertEquals(source.getLo(), other.getLo());
        assertEquals(source.getHi(), other.getHi());
        assertNotSame(source.getLo(), other.getLo());
        assertNotSame(source.getHi(), other.getHi());
    }

    /**
     * Checks that {@code null} corners are kept as {@code null}.
     */
    @Test
    void copy_whenNullCorners_keepsNullCorners() {
        final var box = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});
        box.lo = null;
        box.hi = null;

        final var result = box.copy();
        final var constructed = new BoxND(box);

        assertNull(result.getLo());
        assertNull(result.getHi());
        assertNull(constructed.getLo());
        assertNull(constructed.getHi());

        final var destination = new BoxND(new double[]{-5.0, -6.0, -7.0}, new double[]{8.0, 9.0, 10.0});
        destination.copyFrom(box);
        assertNull(destination.getLo());
        assertNull(destination.getHi());
    }

    /**
     * Checks that copying a box of another concrete class fails and leaves the destination unmodified.
     */
    @Test
    void copyFromAndCopyTo_whenDifferentClass_throwsIllegalArgumentException() {
        final var box = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});
        final var expectedLo = box.getLo().copy();
        final var expectedHi = box.getHi().copy();
        final Box<PointND> subclass = new BoxND(3) {};

        assertThrows(IllegalArgumentException.class, () -> box.copyFrom(subclass));
        assertThrows(IllegalArgumentException.class, () -> subclass.copyTo(box));
        assertThrows(IllegalArgumentException.class, () -> box.copyTo(subclass));

        assertEquals(expectedLo, box.getLo());
        assertEquals(expectedHi, box.getHi());
    }

    /**
     * Checks that {@code null} arguments throw and that copying a box into itself has no effect.
     */
    @Test
    void copyFromAndCopyTo_whenNullOrSelf_throwsNullPointerExceptionOrKeepsState() {
        final var box = new BoxND(new double[]{1.0, 2.0, 3.0}, new double[]{4.0, 5.0, 6.0});
        final var expectedLo = box.getLo().copy();
        final var expectedHi = box.getHi().copy();

        assertThrows(NullPointerException.class, () -> box.copyFrom(null));
        assertThrows(NullPointerException.class, () -> box.copyTo(null));

        box.copyFrom(box);
        box.copyTo(box);

        assertEquals(expectedLo, box.getLo());
        assertEquals(expectedHi, box.getHi());
    }

    /**
     * Absolute error used when comparing computed values.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Minimum random coordinate value.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random coordinate value.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum offset used to place a query point outside of a box along an axis.
     */
    private static final double MIN_OFFSET = 1.0;

    /**
     * Maximum offset used to place a query point outside of a box along an axis.
     */
    private static final double MAX_OFFSET = 50.0;

    /**
     * Default number of dimensions used in tests.
     */
    private static final int DIMENSIONS = 4;

    /**
     * Number of dimensions different from {@link #DIMENSIONS}, used to test mismatches.
     */
    private static final int OTHER_DIMENSIONS = 5;

    /**
     * Low coordinate of each axis of the default unit box.
     */
    private static final double DEFAULT_LO = -0.5;

    /**
     * High coordinate of each axis of the default unit box.
     */
    private static final double DEFAULT_HI = 0.5;

    /**
     * Number of random repetitions of distance tests.
     */
    private static final int TIMES = 50;

    /**
     * Checks that the dimension constructor creates a unit box centred at the origin.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void constructor_whenDimensions_createsUnitBoxCentredAtOrigin(final int dimensions) {
        final var box = new BoxND(dimensions);

        assertEquals(dimensions, box.getDimensions());
        assertEquals(dimensions, box.getLo().getDimensions());
        assertEquals(dimensions, box.getHi().getDimensions());
        for (var i = 0; i < dimensions; i++) {
            assertEquals(DEFAULT_LO, box.getLo().getInhomogeneousCoordinate(i), 0.0);
            assertEquals(DEFAULT_HI, box.getHi().getInhomogeneousCoordinate(i), 0.0);
        }
        assertEquals(1.0, box.getVolume(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the dimension constructor rejects less than one dimension.
     *
     * @param dimensions invalid number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {0, -1})
    void constructor_whenDimensionsLessThanOne_throwsIllegalArgumentException(final int dimensions) {
        assertThrows(IllegalArgumentException.class, () -> new BoxND(dimensions));
    }

    /**
     * Checks that the points constructor keeps provided points.
     */
    @Test
    void constructor_whenValidPoints_keepsProvidedPoints() {
        final var lo = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var hi = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        final var box = new BoxND(lo, hi);

        assertSame(lo, box.getLo());
        assertSame(hi, box.getHi());
        assertEquals(DIMENSIONS, box.getDimensions());
    }

    /**
     * Checks that the points constructor rejects null points.
     */
    @Test
    void constructor_whenNullPoint_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> new BoxND(null, point));
        assertThrows(IllegalArgumentException.class, () -> new BoxND(point, null));
    }

    /**
     * Checks that the points constructor rejects points having different number of dimensions.
     */
    @Test
    void constructor_whenPointsHaveDifferentDimensions_throwsIllegalArgumentException() {
        final var lo = new InhomogeneousPointND(DIMENSIONS);
        final var hi = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> new BoxND(lo, hi));
    }

    /**
     * Checks that the arrays constructor copies provided coordinates.
     */
    @Test
    void constructor_whenValidArrays_copiesCoordinates() {
        final var lo = randomCoordinates(DIMENSIONS);
        final var hi = randomCoordinates(DIMENSIONS);

        final var box = new BoxND(lo, hi);

        assertEquals(DIMENSIONS, box.getDimensions());
        assertArrayEquals(lo, box.getLo().asArray(), 0.0);
        assertArrayEquals(hi, box.getHi().asArray(), 0.0);

        lo[0] += 1.0;
        assertNotEquals(lo[0], box.getLo().getInhomogeneousCoordinate(0));
    }

    /**
     * Checks that the arrays constructor rejects null or empty arrays.
     */
    @Test
    void constructor_whenNullOrEmptyArray_throwsIllegalArgumentException() {
        final var coordinates = new double[DIMENSIONS];
        final var empty = new double[0];

        assertThrows(IllegalArgumentException.class, () -> new BoxND(null, coordinates));
        assertThrows(IllegalArgumentException.class, () -> new BoxND(coordinates, (double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new BoxND(empty, empty));
    }

    /**
     * Checks that the arrays constructor rejects arrays having different length.
     */
    @Test
    void constructor_whenArraysHaveDifferentLength_throwsIllegalArgumentException() {
        final var lo = new double[DIMENSIONS];
        final var hi = new double[OTHER_DIMENSIONS];

        assertThrows(IllegalArgumentException.class, () -> new BoxND(lo, hi));
    }

    /**
     * Checks that a valid low corner is set.
     */
    @Test
    void setLo_whenValid_getLoReturnsSameValue() {
        final var box = new BoxND(DIMENSIONS);
        final var lo = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        box.setLo(lo);

        assertSame(lo, box.getLo());
    }

    /**
     * Checks that an invalid low corner is rejected and the box is left unchanged.
     */
    @Test
    void setLo_whenNullOrDifferentDimensions_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var previous = box.getLo();
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> box.setLo(null));
        assertThrows(IllegalArgumentException.class, () -> box.setLo(other));
        assertSame(previous, box.getLo());
    }

    /**
     * Checks that a valid high corner is set.
     */
    @Test
    void setHi_whenValid_getHiReturnsSameValue() {
        final var box = new BoxND(DIMENSIONS);
        final var hi = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        box.setHi(hi);

        assertSame(hi, box.getHi());
    }

    /**
     * Checks that an invalid high corner is rejected and the box is left unchanged.
     */
    @Test
    void setHi_whenNullOrDifferentDimensions_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var previous = box.getHi();
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> box.setHi(null));
        assertThrows(IllegalArgumentException.class, () -> box.setHi(other));
        assertSame(previous, box.getHi());
    }

    /**
     * Checks that valid bounds are set, even with a number of dimensions different from the previous one.
     */
    @Test
    void setBounds_whenValidPoints_gettersReturnSameValues() {
        final var box = new BoxND(DIMENSIONS);
        final var lo = new InhomogeneousPointND(randomCoordinates(OTHER_DIMENSIONS));
        final var hi = new InhomogeneousPointND(randomCoordinates(OTHER_DIMENSIONS));

        box.setBounds(lo, hi);

        assertSame(lo, box.getLo());
        assertSame(hi, box.getHi());
        assertEquals(OTHER_DIMENSIONS, box.getDimensions());
    }

    /**
     * Checks that invalid bounds are rejected and the box is left unchanged.
     */
    @Test
    void setBounds_whenInvalidPoints_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var previousLo = box.getLo();
        final var previousHi = box.getHi();
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> box.setBounds(null, point));
        assertThrows(IllegalArgumentException.class, () -> box.setBounds(point, (PointND) null));
        assertThrows(IllegalArgumentException.class, () -> box.setBounds(point, other));
        assertSame(previousLo, box.getLo());
        assertSame(previousHi, box.getHi());
    }

    /**
     * Checks that valid coordinate arrays are copied into the bounds.
     */
    @Test
    void setBounds_whenValidArrays_copiesCoordinates() {
        final var box = new BoxND(DIMENSIONS);
        final var lo = randomCoordinates(DIMENSIONS);
        final var hi = randomCoordinates(DIMENSIONS);

        box.setBounds(lo, hi);

        assertArrayEquals(lo, box.getLo().asArray(), 0.0);
        assertArrayEquals(hi, box.getHi().asArray(), 0.0);
    }

    /**
     * Checks that invalid coordinate arrays are rejected.
     */
    @Test
    void setBounds_whenInvalidArrays_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var coordinates = new double[DIMENSIONS];
        final var other = new double[OTHER_DIMENSIONS];

        assertThrows(IllegalArgumentException.class, () -> box.setBounds(null, coordinates));
        assertThrows(IllegalArgumentException.class, () -> box.setBounds(coordinates, (double[]) null));
        assertThrows(IllegalArgumentException.class, () -> box.setBounds(coordinates, other));
    }

    /**
     * Checks that a point inside the box has zero distance.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void getSqrDistance_whenPointInside_returnsZero(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var box = randomBox(randomizer, dimensions);
            final var point = new InhomogeneousPointND(dimensions);
            for (var i = 0; i < dimensions; i++) {
                point.setInhomogeneousCoordinate(i, randomizer.nextDouble(
                        box.getLo().getInhomogeneousCoordinate(i), box.getHi().getInhomogeneousCoordinate(i)));
            }

            assertEquals(0.0, box.getSqrDistance(point), 0.0);
            assertEquals(0.0, box.getDistance(point), 0.0);
        }
    }

    /**
     * Checks the distance of a point outside of the box along a single axis.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void getSqrDistance_whenPointOutsideAlongOneAxis_returnsAxisExcess(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var box = randomBox(randomizer, dimensions);
            final var point = boxCenter(box);
            final var axis = randomizer.nextInt(0, dimensions);
            final var offset = randomizer.nextDouble(MIN_OFFSET, MAX_OFFSET);
            final var below = randomizer.nextBoolean();
            final var value = below ? box.getLo().getInhomogeneousCoordinate(axis) - offset
                    : box.getHi().getInhomogeneousCoordinate(axis) + offset;
            point.setInhomogeneousCoordinate(axis, value);

            assertEquals(offset * offset, box.getSqrDistance(point), ABSOLUTE_ERROR);
            assertEquals(offset, box.getDistance(point), ABSOLUTE_ERROR);
            assertEquals(bruteForceSqrDistance(box, point), box.getSqrDistance(point), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks the distance of a point outside of the box along several axes against a brute-force formula.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void getSqrDistance_whenPointOutsideAlongSeveralAxes_matchesBruteForce(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var box = randomBox(randomizer, dimensions);
            final var point = new InhomogeneousPointND(dimensions);
            var expected = 0.0;
            for (var i = 0; i < dimensions; i++) {
                final var offset = randomizer.nextDouble(MIN_OFFSET, MAX_OFFSET);
                final var value = randomizer.nextBoolean() ? box.getLo().getInhomogeneousCoordinate(i) - offset
                        : box.getHi().getInhomogeneousCoordinate(i) + offset;
                point.setInhomogeneousCoordinate(i, value);
                expected += offset * offset;
            }

            final var sqrDistance = box.getSqrDistance(point);
            assertEquals(expected, sqrDistance, ABSOLUTE_ERROR);
            assertEquals(bruteForceSqrDistance(box, point), sqrDistance, ABSOLUTE_ERROR);
            assertEquals(Math.sqrt(expected), box.getDistance(point), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that distance queries reject null points or points having a different number of dimensions.
     */
    @Test
    void getSqrDistance_whenNullOrDifferentDimensions_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> box.getSqrDistance(null));
        assertThrows(IllegalArgumentException.class, () -> box.getSqrDistance(other));
        assertThrows(IllegalArgumentException.class, () -> box.getDistance(null));
        assertThrows(IllegalArgumentException.class, () -> box.getDistance(other));
    }

    /**
     * Checks that interior and boundary points are contained.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void contains_whenInteriorOrBoundaryPoint_returnsTrue(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        final var box = randomBox(randomizer, dimensions);

        assertTrue(box.contains(boxCenter(box)));
        assertTrue(box.contains(box.getLo()));
        assertTrue(box.contains(box.getHi()));

        final var boundary = boxCenter(box);
        boundary.setInhomogeneousCoordinate(0, box.getHi().getInhomogeneousCoordinate(0));
        assertTrue(box.contains(boundary));
    }

    /**
     * Checks that exterior points are not contained.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void contains_whenExteriorPoint_returnsFalse(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        final var box = randomBox(randomizer, dimensions);
        final var axis = dimensions - 1;

        final var below = boxCenter(box);
        below.setInhomogeneousCoordinate(axis, box.getLo().getInhomogeneousCoordinate(axis) - MIN_OFFSET);
        assertFalse(box.contains(below));

        final var above = boxCenter(box);
        above.setInhomogeneousCoordinate(axis, box.getHi().getInhomogeneousCoordinate(axis) + MIN_OFFSET);
        assertFalse(box.contains(above));
    }

    /**
     * Checks that containment queries reject null points or points having a different number of dimensions.
     */
    @Test
    void contains_whenNullOrDifferentDimensions_throwsIllegalArgumentException() {
        final var box = new BoxND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> box.contains(null));
        assertThrows(IllegalArgumentException.class, () -> box.contains(other));
    }

    /**
     * Checks that the volume is the product of the axis extents.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void getVolume_whenValidBox_returnsProductOfExtents(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        final var box = randomBox(randomizer, dimensions);

        var expected = 1.0;
        for (var i = 0; i < dimensions; i++) {
            expected *= box.getHi().getInhomogeneousCoordinate(i) - box.getLo().getInhomogeneousCoordinate(i);
        }

        assertEquals(expected, box.getVolume(), ABSOLUTE_ERROR * Math.abs(expected));
    }

    /**
     * Checks that a degenerate box (zero extent along one axis) has zero volume.
     */
    @Test
    void getVolume_whenDegenerateBox_returnsZero() {
        final var lo = new double[]{0.0, 1.0, 2.0, 3.0};
        final var hi = new double[]{1.0, 1.0, 4.0, 5.0};

        assertEquals(0.0, new BoxND(lo, hi).getVolume(), 0.0);
    }

    /**
     * Checks that an inverted box (high smaller than low along one axis) has zero volume.
     */
    @Test
    void getVolume_whenInvertedBox_returnsZero() {
        final var lo = new double[]{0.0, 2.0, 2.0, 3.0};
        final var hi = new double[]{1.0, 1.0, 4.0, 5.0};

        assertEquals(0.0, new BoxND(lo, hi).getVolume(), 0.0);
    }

    /**
     * Checks that a box survives a serialization round trip.
     *
     * @throws IOException            if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void serialize_whenDeserialized_returnsEqualBox() throws IOException, ClassNotFoundException {
        final var box1 = new BoxND(randomCoordinates(DIMENSIONS), randomCoordinates(DIMENSIONS));

        final var bytes = SerializationHelper.serialize(box1);
        final var box2 = SerializationHelper.<BoxND>deserialize(bytes);

        assertNotSame(box1, box2);
        assertEquals(box1.getDimensions(), box2.getDimensions());
        assertEquals(box1.getLo(), box2.getLo());
        assertEquals(box1.getHi(), box2.getHi());
    }

    /**
     * Creates an array of random coordinates.
     *
     * @param dimensions number of dimensions.
     * @return array of random coordinates.
     */
    private static double[] randomCoordinates(final int dimensions) {
        final var randomizer = new UniformRandomizer();
        final var result = new double[dimensions];
        for (var i = 0; i < dimensions; i++) {
            result[i] = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        }
        return result;
    }

    /**
     * Creates a random box having a strictly positive extent along every axis.
     *
     * @param randomizer randomizer.
     * @param dimensions number of dimensions.
     * @return random box.
     */
    private static BoxND randomBox(final UniformRandomizer randomizer, final int dimensions) {
        final var lo = new double[dimensions];
        final var hi = new double[dimensions];
        for (var i = 0; i < dimensions; i++) {
            lo[i] = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            hi[i] = lo[i] + randomizer.nextDouble(MIN_OFFSET, MAX_OFFSET);
        }
        return new BoxND(lo, hi);
    }

    /**
     * Returns a new point located at the centre of provided box.
     *
     * @param box box.
     * @return centre of the box.
     */
    private static PointND boxCenter(final BoxND box) {
        return box.getLo().addAndReturnNew(box.getHi()).scaleAndReturnNew(0.5);
    }

    /**
     * Computes the squared distance from a point to a box with a brute-force formula
     * {@code Σ max(0, lo_i - p_i, p_i - hi_i)²}.
     *
     * @param box   box.
     * @param point point.
     * @return squared distance.
     */
    private static double bruteForceSqrDistance(final BoxND box, final PointND point) {
        var result = 0.0;
        for (var i = 0; i < point.getDimensions(); i++) {
            final var p = point.getInhomogeneousCoordinate(i);
            final var excess = Math.max(0.0, Math.max(box.getLo().getInhomogeneousCoordinate(i) - p,
                    p - box.getHi().getInhomogeneousCoordinate(i)));
            result += excess * excess;
        }
        return result;
    }
}
