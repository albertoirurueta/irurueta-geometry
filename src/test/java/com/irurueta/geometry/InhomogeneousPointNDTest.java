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
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link InhomogeneousPointND}, also covering the concrete behaviour inherited from {@link PointND}.
 */
class InhomogeneousPointNDTest {

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() {
        final var source = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertEquals(InhomogeneousPointND.class, copy.getClass());
        assertArrayEquals(source.asArray(), copy.asArray(), 0.0);
        source.setInhomogeneousCoordinate(0, 1000.0);
        assertNotEquals(1000.0, copy.getInhomogeneousCoordinate(0), 0.0);
        copy.setInhomogeneousCoordinate(1, 2000.0);
        assertNotEquals(2000.0, source.getInhomogeneousCoordinate(1), 0.0);
    }

    @Test
    void constructor_whenSameClassProvided_createsIndependentExactCopy() {
        final var source = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        final var copy = new InhomogeneousPointND(source);

        assertNotSame(source, copy);
        assertArrayEquals(source.asArray(), copy.asArray(), 0.0);
        source.setInhomogeneousCoordinate(0, 1000.0);
        assertNotEquals(1000.0, copy.getInhomogeneousCoordinate(0), 0.0);
    }

    @Test
    void constructor_whenSameClassIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new InhomogeneousPointND((InhomogeneousPointND) null));
    }

    @Test
    void copyFrom_whenSameDimensions_replacesCoordinatesWithoutSharingArray() {
        final var source = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var destination = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        destination.copyFrom(source);

        assertArrayEquals(source.asArray(), destination.asArray(), 0.0);
        source.setInhomogeneousCoordinate(0, 1000.0);
        assertNotEquals(1000.0, destination.getInhomogeneousCoordinate(0), 0.0);
    }

    @Test
    void copyFrom_whenDifferentDimensions_throwsIllegalArgumentExceptionAndKeepsDestination() {
        final var destination = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var expected = destination.asArray();
        final var other = new InhomogeneousPointND(randomCoordinates(OTHER_DIMENSIONS));

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));

        assertArrayEquals(expected, destination.asArray(), 0.0);
    }

    @Test
    void copyFrom_whenDifferentConcreteClass_throwsIllegalArgumentException() {
        final var destination = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var other = new InhomogeneousPointND(randomCoordinates(DIMENSIONS)) {
        };

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopiedIntoItself_hasNoEffect() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var expected = point.asArray();

        point.copyFrom(point);

        assertArrayEquals(expected, point.asArray(), 0.0);
    }

    @Test
    void copyTo_whenThroughPointNDReferences_keepsConcreteType() {
        final PointND source = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final PointND result = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        source.copyTo(result);
        final var copy = source.copy();

        assertEquals(InhomogeneousPointND.class, result.getClass());
        assertEquals(InhomogeneousPointND.class, copy.getClass());
        assertArrayEquals(source.asArray(), result.asArray(), 0.0);
        assertArrayEquals(source.asArray(), copy.asArray(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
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
     * Default number of dimensions used in tests.
     */
    private static final int DIMENSIONS = 4;

    /**
     * Number of dimensions different from {@link #DIMENSIONS}, used to test mismatches.
     */
    private static final int OTHER_DIMENSIONS = 5;

    /**
     * Number of points used in centroid tests.
     */
    private static final int NUM_POINTS = 10;

    /**
     * Small offset used to test comparisons with a threshold.
     */
    private static final double SMALL_OFFSET = 1e-3;

    /**
     * Threshold larger than {@link #SMALL_OFFSET}.
     */
    private static final double LARGE_THRESHOLD = 1e-2;

    /**
     * Threshold smaller than {@link #SMALL_OFFSET}.
     */
    private static final double SMALL_THRESHOLD = 1e-4;

    /**
     * Scale factor used in scale tests.
     */
    private static final double SCALE_FACTOR = 2.5;

    /**
     * Homogeneous weight used to build homogeneous 3D points.
     */
    private static final double HOM_W = 2.0;

    /**
     * Coordinates used in toString test.
     */
    private static final double[] TO_STRING_COORDINATES = {1.0, 2.0, 3.0};

    /**
     * Expected textual representation of {@link #TO_STRING_COORDINATES}.
     */
    private static final String EXPECTED_TO_STRING = "PointND[1.0, 2.0, 3.0]";

    /**
     * Checks that coordinates provided to the constructor are copied.
     */
    @Test
    void constructor_whenCoordinatesProvided_copiesCoordinates() {
        final var coordinates = randomCoordinates(DIMENSIONS);

        final var point = new InhomogeneousPointND(coordinates);
        final var expected = coordinates.clone();
        coordinates[0] += 1.0;

        assertEquals(DIMENSIONS, point.getDimensions());
        assertArrayEquals(expected, point.getCoordinates(), 0.0);
    }

    /**
     * Checks that null coordinates are rejected.
     */
    @Test
    void constructor_whenCoordinatesNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InhomogeneousPointND((double[]) null));
    }

    /**
     * Checks that empty coordinates are rejected.
     */
    @Test
    void constructor_whenCoordinatesEmpty_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InhomogeneousPointND(new double[0]));
    }

    /**
     * Checks that a point created from a number of dimensions is located at the origin.
     */
    @Test
    void constructor_whenDimensionsProvided_createsOrigin() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertEquals(DIMENSIONS, point.getDimensions());
        assertArrayEquals(new double[DIMENSIONS], point.asArray(), 0.0);
    }

    /**
     * Checks that a number of dimensions less than 1 is rejected.
     */
    @Test
    void constructor_whenDimensionsLessThanOne_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InhomogeneousPointND(0));
    }

    /**
     * Checks that the copy constructor copies coordinates into an independent instance.
     */
    @Test
    void constructor_whenPointNDProvided_createsIndependentCopy() {
        final var original = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        final var copy = new InhomogeneousPointND((PointND) original);
        original.setInhomogeneousCoordinate(0, original.getInhomogeneousCoordinate(0) + 1.0);

        assertEquals(DIMENSIONS, copy.getDimensions());
        assertNotEquals(original.getInhomogeneousCoordinate(0), copy.getInhomogeneousCoordinate(0));
        assertEquals(original.getInhomogeneousCoordinate(1), copy.getInhomogeneousCoordinate(1), 0.0);
    }

    /**
     * Checks that a null point is rejected by the copy constructor.
     */
    @Test
    void constructor_whenPointNDNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InhomogeneousPointND((PointND) null));
    }

    /**
     * Checks conversion from an inhomogeneous 2D point.
     */
    @Test
    void constructor_whenInhomogeneousPoint2DProvided_copiesInhomogeneousCoordinates() {
        final var coordinates = randomCoordinates(Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH);
        final var point2D = new InhomogeneousPoint2D(coordinates[0], coordinates[1]);

        final var point = new InhomogeneousPointND(point2D);

        assertEquals(Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH, point.getDimensions());
        assertArrayEquals(coordinates, point.asArray(), 0.0);
    }

    /**
     * Checks conversion from a homogeneous 3D point.
     */
    @Test
    void constructor_whenHomogeneousPoint3DProvided_copiesInhomogeneousCoordinates() {
        final var coordinates = randomCoordinates(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH);
        final var point3D = new HomogeneousPoint3D(coordinates[0] * HOM_W, coordinates[1] * HOM_W,
                coordinates[2] * HOM_W, HOM_W);

        final var point = new InhomogeneousPointND(point3D);

        assertEquals(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, point.getDimensions());
        assertArrayEquals(coordinates, point.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a null generic point is rejected.
     */
    @Test
    void constructor_whenGenericPointNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InhomogeneousPointND((Point<?>) null));
    }

    /**
     * Checks that setting and getting a coordinate at a valid index works.
     */
    @Test
    void setInhomogeneousCoordinate_whenIndexValid_getterReturnsSameValue() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var value = new UniformRandomizer().nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        point.setInhomogeneousCoordinate(DIMENSIONS - 1, value);

        assertEquals(value, point.getInhomogeneousCoordinate(DIMENSIONS - 1), 0.0);
    }

    /**
     * Checks that an invalid index is rejected when getting a coordinate.
     *
     * @param index invalid index.
     */
    @ParameterizedTest
    @ValueSource(ints = {-1, DIMENSIONS})
    void getInhomogeneousCoordinate_whenIndexInvalid_throwsIllegalArgumentException(final int index) {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.getInhomogeneousCoordinate(index));
    }

    /**
     * Checks that an invalid index is rejected when setting a coordinate.
     *
     * @param index invalid index.
     */
    @ParameterizedTest
    @ValueSource(ints = {-1, DIMENSIONS})
    void setInhomogeneousCoordinate_whenIndexInvalid_throwsIllegalArgumentException(final int index) {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.setInhomogeneousCoordinate(index, 1.0));
    }

    /**
     * Checks that returned coordinates are a copy of the internal ones.
     */
    @Test
    void getCoordinates_whenModified_doesNotChangePoint() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var expected = point.asArray();

        final var coordinates = point.getCoordinates();
        coordinates[0] += 1.0;

        assertArrayEquals(expected, point.asArray(), 0.0);
    }

    /**
     * Checks that coordinates of the right length are set.
     */
    @Test
    void setCoordinates_whenArrayHasRightLength_setsCoordinates() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var coordinates = randomCoordinates(DIMENSIONS);

        point.setCoordinates(coordinates);

        assertArrayEquals(coordinates, point.getCoordinates(), 0.0);
    }

    /**
     * Checks that coordinates of a wrong length are rejected.
     */
    @Test
    void setCoordinates_whenArrayHasWrongLength_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var coordinates = new double[OTHER_DIMENSIONS];

        assertThrows(IllegalArgumentException.class, () -> point.setCoordinates(coordinates));
    }

    /**
     * Checks that null coordinates are rejected.
     */
    @Test
    void setCoordinates_whenArrayNull_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.setCoordinates((double[]) null));
    }

    /**
     * Checks that coordinates are copied from a point with the same dimensions.
     */
    @Test
    void setCoordinates_whenPointHasSameDimensions_copiesCoordinates() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        point.setCoordinates(other);

        assertArrayEquals(other.asArray(), point.asArray(), 0.0);
    }

    /**
     * Checks that a point with different dimensions is rejected.
     */
    @Test
    void setCoordinates_whenPointHasDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.setCoordinates(other));
    }

    /**
     * Checks that a null point is rejected.
     */
    @Test
    void setCoordinates_whenPointNull_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.setCoordinates((PointND) null));
    }

    /**
     * Checks that coordinates are stored into an array of the right length.
     */
    @Test
    void asArray_whenResultHasRightLength_storesCoordinates() {
        final var coordinates = randomCoordinates(DIMENSIONS);
        final var point = new InhomogeneousPointND(coordinates);
        final var result = new double[DIMENSIONS];

        point.asArray(result);

        assertArrayEquals(coordinates, result, 0.0);
    }

    /**
     * Checks that a result array of a wrong length is rejected.
     */
    @Test
    void asArray_whenResultHasWrongLength_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var result = new double[OTHER_DIMENSIONS];

        assertThrows(IllegalArgumentException.class, () -> point.asArray(result));
    }

    /**
     * Checks that a null result array is rejected.
     */
    @Test
    void asArray_whenResultNull_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.asArray(null));
    }

    /**
     * Checks distances against a brute-force formula for several numbers of dimensions.
     *
     * @param dimensions number of dimensions.
     */
    @ParameterizedTest
    @ValueSource(ints = {1, 4, 7})
    void distanceTo_whenSameDimensions_matchesBruteForce(final int dimensions) {
        final var a = randomCoordinates(dimensions);
        final var b = randomCoordinates(dimensions);
        var expectedSqr = 0.0;
        for (var i = 0; i < dimensions; i++) {
            expectedSqr += (a[i] - b[i]) * (a[i] - b[i]);
        }
        final var pointA = new InhomogeneousPointND(a);
        final var pointB = new InhomogeneousPointND(b);

        assertEquals(expectedSqr, pointA.sqrDistanceTo(pointB), ABSOLUTE_ERROR);
        assertEquals(Math.sqrt(expectedSqr), pointA.distanceTo(pointB), ABSOLUTE_ERROR);
        assertEquals(0.0, pointA.distanceTo(pointA), 0.0);
    }

    /**
     * Checks that distances to a point with different dimensions are rejected.
     */
    @Test
    void distanceTo_whenDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.distanceTo(other));
        assertThrows(IllegalArgumentException.class, () -> point.sqrDistanceTo(other));
    }

    /**
     * Checks that distances to a null point are rejected.
     */
    @Test
    void sqrDistanceTo_whenPointNull_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.sqrDistanceTo(null));
    }

    /**
     * Checks equality with a threshold for close and far points.
     */
    @Test
    void equals_whenThresholdProvided_comparesCoordinatesWithinThreshold() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var other = new InhomogeneousPointND(point);
        other.setInhomogeneousCoordinate(0, other.getInhomogeneousCoordinate(0) + SMALL_OFFSET);

        assertTrue(point.equals(other, LARGE_THRESHOLD));
        assertFalse(point.equals(other, SMALL_THRESHOLD));
    }

    /**
     * Checks that points with different dimensions or null points are never equal.
     */
    @Test
    void equals_whenDifferentDimensionsOrNull_returnsFalse() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertFalse(point.equals(other, LARGE_THRESHOLD));
        assertFalse(point.equals((PointND) null, LARGE_THRESHOLD));
        assertFalse(point.equals(other));
    }

    /**
     * Checks that a negative threshold is rejected.
     */
    @Test
    void equals_whenThresholdNegative_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.equals(other, -1.0));
    }

    /**
     * Checks equality with the default threshold and against arbitrary objects.
     */
    @Test
    void equals_whenObjectProvided_returnsExpectedValue() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var equal = new InhomogeneousPointND(point);
        final var different = new InhomogeneousPointND(DIMENSIONS);
        final Object notAPoint = "not a point";

        assertEquals(point, point);
        assertEquals(point, equal);
        assertTrue(point.equals(equal));
        assertNotEquals(point, different);
        assertNotEquals(point, notAPoint);
        assertNotEquals(null, point);
    }

    /**
     * Checks that equal points have the same hash code.
     */
    @Test
    void hashCode_whenPointsEqual_returnsSameValue() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        final var equal = new InhomogeneousPointND(point);

        assertEquals(point.hashCode(), equal.hashCode());
    }

    /**
     * Checks that points differing only in the sign of zero coordinates are equal and have the same hash code.
     */
    @Test
    void hashCode_whenCoordinatesDifferInSignOfZero_returnsSameValue() {
        final var point = new InhomogeneousPointND(0.0, 1.0, 0.0);
        final var negativeZero = new InhomogeneousPointND(-0.0, 1.0, -0.0);

        assertEquals(point, negativeZero);
        assertEquals(point.hashCode(), negativeZero.hashCode());
    }

    /**
     * Checks the textual representation of a point.
     */
    @Test
    void toString_whenCalled_returnsCoordinates() {
        final var point = new InhomogeneousPointND(TO_STRING_COORDINATES);

        assertEquals(EXPECTED_TO_STRING, point.toString());
    }

    /**
     * Checks that a point with finite coordinates is finite.
     */
    @Test
    void isFinite_whenAllCoordinatesFinite_returnsTrue() {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        assertTrue(point.isFinite());
    }

    /**
     * Checks that a point with a non-finite coordinate is not finite.
     *
     * @param value non-finite value.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void isFinite_whenCoordinateNotFinite_returnsFalse(final double value) {
        final var point = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));
        point.setInhomogeneousCoordinate(DIMENSIONS - 1, value);

        assertFalse(point.isFinite());
    }

    /**
     * Checks the dot product against a brute-force formula.
     */
    @Test
    void dotProduct_whenSameDimensions_matchesBruteForce() {
        final var a = randomCoordinates(DIMENSIONS);
        final var b = randomCoordinates(DIMENSIONS);
        var expected = 0.0;
        for (var i = 0; i < DIMENSIONS; i++) {
            expected += a[i] * b[i];
        }

        final var result = new InhomogeneousPointND(a).dotProduct(new InhomogeneousPointND(b));

        assertEquals(expected, result, ABSOLUTE_ERROR);
    }

    /**
     * Checks that the dot product with a point of different dimensions is rejected.
     */
    @Test
    void dotProduct_whenDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.dotProduct(other));
    }

    /**
     * Checks addition into a separate result and into a new instance.
     */
    @Test
    void add_whenSameDimensions_storesSum() {
        final var a = randomCoordinates(DIMENSIONS);
        final var b = randomCoordinates(DIMENSIONS);
        final var expected = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            expected[i] = a[i] + b[i];
        }
        final var pointA = new InhomogeneousPointND(a);
        final var pointB = new InhomogeneousPointND(b);
        final var result = new InhomogeneousPointND(DIMENSIONS);

        pointA.add(pointB, result);
        final var newResult = pointA.addAndReturnNew(pointB);

        assertArrayEquals(expected, result.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(expected, newResult.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(a, pointA.asArray(), 0.0);
    }

    /**
     * Checks addition when the result aliases this point.
     */
    @Test
    void add_whenResultIsThis_storesSumInPlace() {
        final var a = randomCoordinates(DIMENSIONS);
        final var b = randomCoordinates(DIMENSIONS);
        final var expected = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            expected[i] = a[i] + b[i];
        }
        final var pointA = new InhomogeneousPointND(a);

        pointA.add(new InhomogeneousPointND(b), pointA);

        assertArrayEquals(expected, pointA.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that addition with mismatched dimensions is rejected.
     */
    @Test
    void add_whenDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var same = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.add(other, same));
        assertThrows(IllegalArgumentException.class, () -> point.add(same, other));
        assertThrows(IllegalArgumentException.class, () -> point.add(same, null));
        assertThrows(IllegalArgumentException.class, () -> point.addAndReturnNew(other));
    }

    /**
     * Checks subtraction into a separate result and into a new instance.
     */
    @Test
    void subtract_whenSameDimensions_storesDifference() {
        final var a = randomCoordinates(DIMENSIONS);
        final var b = randomCoordinates(DIMENSIONS);
        final var expected = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            expected[i] = a[i] - b[i];
        }
        final var pointA = new InhomogeneousPointND(a);
        final var pointB = new InhomogeneousPointND(b);
        final var result = new InhomogeneousPointND(DIMENSIONS);

        pointA.subtract(pointB, result);
        final var newResult = pointA.subtractAndReturnNew(pointB);

        assertArrayEquals(expected, result.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(expected, newResult.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks subtraction when the result aliases the subtracted point.
     */
    @Test
    void subtract_whenResultIsOperand_storesDifferenceInPlace() {
        final var a = randomCoordinates(DIMENSIONS);
        final var b = randomCoordinates(DIMENSIONS);
        final var expected = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            expected[i] = a[i] - b[i];
        }
        final var pointB = new InhomogeneousPointND(b);

        new InhomogeneousPointND(a).subtract(pointB, pointB);

        assertArrayEquals(expected, pointB.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that subtraction with mismatched dimensions is rejected.
     */
    @Test
    void subtract_whenDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var same = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.subtract(other, same));
        assertThrows(IllegalArgumentException.class, () -> point.subtract(same, other));
        assertThrows(IllegalArgumentException.class, () -> point.subtractAndReturnNew(other));
    }

    /**
     * Checks scaling into a separate result, in place and into a new instance.
     */
    @Test
    void scale_whenSameDimensions_storesScaledPoint() {
        final var a = randomCoordinates(DIMENSIONS);
        final var expected = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            expected[i] = SCALE_FACTOR * a[i];
        }
        final var pointA = new InhomogeneousPointND(a);
        final var result = new InhomogeneousPointND(DIMENSIONS);

        pointA.scale(SCALE_FACTOR, result);
        final var newResult = pointA.scaleAndReturnNew(SCALE_FACTOR);
        pointA.scale(SCALE_FACTOR, pointA);

        assertArrayEquals(expected, result.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(expected, newResult.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(expected, pointA.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that scaling into a result with different dimensions is rejected.
     */
    @Test
    void scale_whenResultHasDifferentDimensions_throwsIllegalArgumentException() {
        final var point = new InhomogeneousPointND(DIMENSIONS);
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> point.scale(SCALE_FACTOR, other));
    }

    /**
     * Checks the centroid against the mean of the coordinates.
     */
    @Test
    void centroid_whenValidPoints_returnsMeanCoordinates() {
        final var points = new ArrayList<InhomogeneousPointND>();
        final var expected = new double[DIMENSIONS];
        for (var j = 0; j < NUM_POINTS; j++) {
            final var coordinates = randomCoordinates(DIMENSIONS);
            for (var i = 0; i < DIMENSIONS; i++) {
                expected[i] += coordinates[i] / NUM_POINTS;
            }
            points.add(new InhomogeneousPointND(coordinates));
        }
        final var result = new InhomogeneousPointND(DIMENSIONS);

        PointND.centroid(points, result);
        final var centroid = PointND.centroid(points);

        assertArrayEquals(expected, result.asArray(), ABSOLUTE_ERROR);
        assertArrayEquals(expected, centroid.asArray(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that invalid collections are rejected when computing a centroid.
     */
    @Test
    void centroid_whenInvalidPoints_throwsIllegalArgumentException() {
        final var empty = List.<PointND>of();
        final var mixed = List.<PointND>of(new InhomogeneousPointND(DIMENSIONS),
                new InhomogeneousPointND(OTHER_DIMENSIONS));
        final var withNull = new ArrayList<PointND>();
        withNull.add(new InhomogeneousPointND(DIMENSIONS));
        withNull.add(null);
        final var result = new InhomogeneousPointND(DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(null));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(empty));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(mixed));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(withNull));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(null, result));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(empty, result));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(mixed, result));
    }

    /**
     * Checks that an invalid result is rejected when computing a centroid.
     */
    @Test
    void centroid_whenResultInvalid_throwsIllegalArgumentException() {
        final var points = List.<PointND>of(new InhomogeneousPointND(DIMENSIONS),
                new InhomogeneousPointND(DIMENSIONS));
        final var other = new InhomogeneousPointND(OTHER_DIMENSIONS);

        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(points, null));
        assertThrows(IllegalArgumentException.class, () -> PointND.centroid(points, other));
    }

    /**
     * Checks the factory creating a point from coordinates.
     */
    @Test
    void create_whenCoordinatesProvided_returnsInhomogeneousPoint() {
        final var coordinates = randomCoordinates(DIMENSIONS);

        final var point = PointND.create(coordinates);

        assertInstanceOf(InhomogeneousPointND.class, point);
        assertArrayEquals(coordinates, point.asArray(), 0.0);
    }

    /**
     * Checks the factory creating a point from a number of dimensions.
     */
    @Test
    void create_whenDimensionsProvided_returnsOrigin() {
        final var point = PointND.create(DIMENSIONS);

        assertInstanceOf(InhomogeneousPointND.class, point);
        assertEquals(DIMENSIONS, point.getDimensions());
        assertArrayEquals(new double[DIMENSIONS], point.asArray(), 0.0);
    }

    /**
     * Checks that the factories reject invalid input.
     */
    @Test
    void create_whenInvalidInput_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> PointND.create(0));
        assertThrows(IllegalArgumentException.class, () -> PointND.create(new double[0]));
    }

    /**
     * Checks that a point survives a serialization round trip.
     *
     * @throws IOException            if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void serialize_whenDeserialized_returnsEqualPoint() throws IOException, ClassNotFoundException {
        final var point1 = new InhomogeneousPointND(randomCoordinates(DIMENSIONS));

        final var bytes = SerializationHelper.serialize(point1);
        final var point2 = SerializationHelper.<InhomogeneousPointND>deserialize(bytes);

        assertEquals(point1, point2);
        assertNotSame(point1, point2);
        assertArrayEquals(point1.asArray(), point2.asArray(), 0.0);
    }

    /**
     * Creates an array of random coordinates.
     *
     * @param dimensions number of dimensions.
     * @return array of random coordinates.
     */
    private static double[] randomCoordinates(final int dimensions) {
        final var result = new double[dimensions];
        new UniformRandomizer().fill(result, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        return result;
    }
}
