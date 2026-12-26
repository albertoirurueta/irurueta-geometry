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
package com.irurueta.geometry.distortion;

import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.SerializationHelper;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link RationalDistortion}.
 */
class RationalDistortionTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    // Reference values generated with OpenCV 4.14.0 (projectPoints, undistortPoints) and pycolmap 3.13.0 using
    // focal length 1 and principal point 0, parameters k1, k2, p1, p2, k3, k4, k5, k6.
    private static final double[] RATIONAL = {0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.06, 0.004};

    private static final double[][] RATIONAL_VALUES = {
            {0.1, -0.2, 0.09888339503247923, -0.19780179006495843},
            {0.3, 0.25, 0.2904694497763388, 0.24233999981361568},
            {-0.45, 0.35, -0.42030809745329023, 0.3270362980192257},
            {0.5, -0.5, 0.44531606467870644, -0.44521606467870645},
            {-0.6, -0.4, -0.5340705544638797, -0.35516303630925317}
    };

    // BROWN_CONRADY values generated with OpenCV 4.14.0 with parameters k1, k2, p1, p2, k3.
    private static final double[] BROWN_CONRADY = {-0.28, 0.09, 0.0012, -0.0008, -0.012, 0.0, 0.0, 0.0};

    private static final double[][] BROWN_CONRADY_VALUES = {
            {0.1, -0.2, 0.09851835, -0.1970567},
            {0.3, 0.25, 0.28771915106875, 0.24005062589062498},
            {-0.45, 0.35, -0.414104440625, 0.322269009375},
            {0.5, -0.5, 0.4391, -0.4389},
            {-0.6, -0.4, -0.5266452224, -0.3501954816}
    };

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{0.1, -0.05, 0.001, 0.002, 0.01, 0.2, -0.01, 0.003};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new RationalDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new RationalDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getK1(), distortion.getK1());
        assertEquals(expected.getK2(), distortion.getK2());
        assertEquals(expected.getP1(), distortion.getP1());
        assertEquals(expected.getP2(), distortion.getP2());
        assertEquals(expected.getK3(), distortion.getK3());
        assertEquals(expected.getK4(), distortion.getK4());
        assertEquals(expected.getK5(), distortion.getK5());
        assertEquals(expected.getK6(), distortion.getK6());
        final var point = new InhomogeneousPoint2D(0.2, -0.15);
        final var distorted = distortion.distort(point);
        final var expectedDistorted = expected.distort(point);
        assertEquals(expectedDistorted.getInhomX(), distorted.getInhomX());
        assertEquals(expectedDistorted.getInhomY(), distorted.getInhomY());
        final var undistorted = distortion.undistort(distorted);
        final var expectedUndistorted = expected.undistort(expectedDistorted);
        assertEquals(expectedUndistorted.getInhomX(), undistorted.getInhomX());
        assertEquals(expectedUndistorted.getInhomY(), undistorted.getInhomY());

        final var result = new double[values.length + 2];
        distortion.parameters(result, 1);
        assertEquals(0.0, result[0]);
        assertArrayEquals(values, Arrays.copyOfRange(result, 1, values.length + 1));
        assertEquals(0.0, result[values.length + 1]);
    }

    @Test
    void constructor_whenNoArguments_hasZeroParameters() {
        final var distortion = new RationalDistortion();

        assertArrayEquals(new double[8], distortion.getParameters(), 0.0);
        assertEquals(DistortionKind.RATIONAL_DISTORTION, distortion.getKind());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
        assertTrue(distortion.isDistortClosedForm());
        assertFalse(distortion.isUndistortClosedForm());
    }

    @Test
    void constructor_whenNamedParameters_setsParameters() {
        final var distortion = new RationalDistortion(1, 2, 3, 4, 5, 6, 7, 8);

        assertArrayEquals(new double[]{1, 2, 3, 4, 5, 6, 7, 8}, distortion.getParameters(), 0.0);
        assertEquals(1.0, distortion.getK1(), 0.0);
        assertEquals(2.0, distortion.getK2(), 0.0);
        assertEquals(3.0, distortion.getP1(), 0.0);
        assertEquals(4.0, distortion.getP2(), 0.0);
        assertEquals(5.0, distortion.getK3(), 0.0);
        assertEquals(6.0, distortion.getK4(), 0.0);
        assertEquals(7.0, distortion.getK5(), 0.0);
        assertEquals(8.0, distortion.getK6(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> new RationalDistortion(1, 2, 3, 4, 5, 6, 7, Double.NaN));
    }

    @Test
    void constructor_whenArray_copiesParameters() {
        final var parameters = RATIONAL.clone();
        final var distortion = new RationalDistortion(parameters);
        parameters[0] = 100.0;

        assertArrayEquals(RATIONAL, distortion.getParameters(), 0.0);
        assertEquals(0.15, distortion.getK1(), 0.0);
    }

    @Test
    void constructor_whenWrongLengthOrInvalidArray_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new RationalDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new RationalDistortion(new double[7]));
        assertThrows(IllegalArgumentException.class, () -> new RationalDistortion(new double[9]));
        assertThrows(IllegalArgumentException.class,
                () -> new RationalDistortion(new double[]{0, 0, 0, 0, 0, 0, 0, Double.POSITIVE_INFINITY}));
    }

    @Test
    void setters_whenValid_updateParametersInOrder() {
        final var distortion = new RationalDistortion();

        distortion.setK1(1.0);
        distortion.setK2(2.0);
        distortion.setP1(3.0);
        distortion.setP2(4.0);
        distortion.setK3(5.0);
        distortion.setK4(6.0);
        distortion.setK5(7.0);
        distortion.setK6(8.0);

        assertArrayEquals(new double[]{1, 2, 3, 4, 5, 6, 7, 8}, distortion.getParameters(), 0.0);
        assertEquals(8.0, distortion.getK6(), 0.0);
    }

    @Test
    void setters_whenNotFinite_throwIllegalArgumentException() {
        final var distortion = new RationalDistortion(RATIONAL);

        assertThrows(IllegalArgumentException.class, () -> distortion.setK1(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> distortion.setK6(Double.NEGATIVE_INFINITY));

        assertArrayEquals(RATIONAL, distortion.getParameters(), 0.0);
        assertEquals(0.15, distortion.getK1(), 0.0);
    }

    @Test
    void setParameters_whenWrongLength_throwsIllegalArgumentException() {
        final var distortion = new RationalDistortion(RATIONAL);

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[5]));

        assertArrayEquals(RATIONAL, distortion.getParameters(), 0.0);
    }

    @Test
    void setParameters_whenValid_replacesParameters() {
        final var distortion = new RationalDistortion();

        distortion.setParameters(RATIONAL);

        assertArrayEquals(RATIONAL, distortion.getParameters(), 0.0);
        assertEquals(0.004, distortion.getK6(), 0.0);
        assertNotSame(distortion.getParameters(), distortion.getParameters());
    }

    @Test
    void distort_whenReferenceValues_matchesOpenCvAndColmap() throws NotSupportedException, DistortionException {
        assertDistort(new RationalDistortion(RATIONAL), RATIONAL_VALUES);
    }

    @Test
    void undistort_whenReferenceValues_matchesOpenCvAndColmap() throws NotSupportedException, DistortionException {
        assertUndistort(new RationalDistortion(RATIONAL), RATIONAL_VALUES);
    }

    @Test
    void distort_whenDenominatorTermsAreZero_matchesBrownConrady() throws NotSupportedException,
            DistortionException {
        assertDistort(new RationalDistortion(BROWN_CONRADY), BROWN_CONRADY_VALUES);
    }

    @Test
    void undistort_whenDenominatorTermsAreZero_matchesBrownConrady() throws NotSupportedException,
            DistortionException {
        assertUndistort(new RationalDistortion(BROWN_CONRADY), BROWN_CONRADY_VALUES);
    }

    @Test
    void undistort_whenGridOfPoints_roundTripRecoversPoints() throws NotSupportedException, DistortionException {
        final var distortion = new RationalDistortion(RATIONAL);

        for (var i = -7; i <= 7; i++) {
            for (var j = -7; j <= 7; j++) {
                final var x = i * 0.1;
                final var y = j * 0.1;
                final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
                final var undistorted = distortion.undistort(distorted);

                assertEquals(x, undistorted.getInhomX(), ABSOLUTE_ERROR);
                assertEquals(y, undistorted.getInhomY(), ABSOLUTE_ERROR);
            }
        }
    }

    @Test
    void distortAndUndistort_whenZeroParameters_returnSamePoint() throws NotSupportedException,
            DistortionException {
        final var distortion = new RationalDistortion();
        final var point = new InhomogeneousPoint2D(0.3, -0.4);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(point);

        assertEquals(0.3, distorted.getInhomX(), 0.0);
        assertEquals(-0.4, distorted.getInhomY(), 0.0);
        assertEquals(0.3, undistorted.getInhomX(), 0.0);
        assertEquals(-0.4, undistorted.getInhomY(), 0.0);
    }

    @Test
    void distortAndUndistort_whenOrigin_returnOrigin() throws NotSupportedException, DistortionException {
        final var distortion = new RationalDistortion(RATIONAL);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), 0.0);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(0.0, undistorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, undistorted.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void distort_whenDenominatorIsNotPositive_throwsDistortionException() {
        final var distortion = new RationalDistortion(0, 0, 0, 0, 0, -1.0, 0, 0);
        final var point = new InhomogeneousPoint2D(1.0, 0.0);
        final var result = new InhomogeneousPoint2D();

        assertThrows(DistortionException.class, () -> distortion.distort(point, result));
    }

    void undistort_whenDistortedPointIsBeyondPole_returnsPointBeforePole()
            throws NotSupportedException, DistortionException {
        // the distorted radius is r / (1 - r^2) = 1 for r = (sqrt(5) - 1) / 2, which is before the pole at r = 1,
        // although the distorted point itself is the start of the iterations beyond the pole
        final var distortion = new RationalDistortion(0, 0, 0, 0, 0, -1.0, 0, 0);
        final var point = new InhomogeneousPoint2D(1.0, 0.0);
        final var result = new InhomogeneousPoint2D();

        distortion.undistort(point, result);

        assertEquals((Math.sqrt(5.0) - 1.0) / 2.0, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void undistort_whenNotEnoughIterations_throwsDistortionException() {
        final var distortion = new RationalDistortion(RATIONAL);
        final var point = new InhomogeneousPoint2D(0.4453, -0.4452);
        final var result = new InhomogeneousPoint2D();

        assertThrows(DistortionException.class, () -> distortion.undistort(point, result, 1, 1e-15));
    }

    @Test
    void undistort_whenInvalidIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new RationalDistortion(RATIONAL);
        final var point = new InhomogeneousPoint2D(0.1, 0.1);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-9));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 10, 0.0));
    }

    @Test
    void serialize_whenRoundTrip_preservesParameters() throws IOException, ClassNotFoundException,
            NotSupportedException, DistortionException {
        final var distortion1 = new RationalDistortion(RATIONAL);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<RationalDistortion>deserialize(bytes);

        assertNotSame(distortion1, distortion2);
        assertArrayEquals(RATIONAL, distortion2.getParameters(), 0.0);
        assertEquals(0.35, distortion2.getK4(), 0.0);
        assertDistort(distortion2, RATIONAL_VALUES);
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new RationalDistortion(RATIONAL),
                new RationalDistortion(new double[]{0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.0, 0.0}),
                new RationalDistortion(new double[8])
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.distort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new RationalDistortion(RATIONAL),
                new RationalDistortion(new double[]{0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.0, 0.0}),
                new RationalDistortion(new double[8])
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new RationalDistortion(RATIONAL),
                new RationalDistortion(new double[]{0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.0, 0.0}),
                new RationalDistortion(new double[8])
        };
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        for (final var distortion : distortions) {
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));
            assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void distort_whenResultOverflows_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new RationalDistortion(RATIONAL),
                new RationalDistortion(new double[]{0.15, -0.05, 0.0011, -0.0009, 0.01, 0.35, 0.0, 0.0})
        };
        for (final var distortion : distortions) {
            final var point = new InhomogeneousPoint2D(1e200, 0.0);
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(RationalDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{0.05, 0.01, -0.001, 0.001, 0.0, 0.02, 0.0, 0.0});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.05, 0.01, -0.001, 0.001, 0.0, 0.02, 0.0, 0.0});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});

        final var copy = new RationalDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new RationalDistortion((RationalDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final var other = new RationalDistortion(new double[]{0.05, 0.01, -0.001, 0.001, 0.0, 0.02, 0.0, 0.0});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final var expected = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final Distortion different = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final var expected = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final var result = new RationalDistortion(new double[]{0.05, 0.01, -0.001, 0.001, 0.0, 0.02, 0.0, 0.0});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});
        final Distortion result = new BrownConradyDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new RationalDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003, 0.01, 0.002, 0.001});

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertSameMapping(final Distortion expected, final Distortion actual)
            throws NotSupportedException, DistortionException {
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expectedDistorted = expected.distort(point);
        final var actualDistorted = actual.distort(point);
        assertEquals(expectedDistorted.getInhomX(), actualDistorted.getInhomX(), 0.0);
        assertEquals(expectedDistorted.getInhomY(), actualDistorted.getInhomY(), 0.0);

        final var expectedUndistorted = expected.undistort(expectedDistorted);
        final var actualUndistorted = actual.undistort(actualDistorted);
        assertEquals(expectedUndistorted.getInhomX(), actualUndistorted.getInhomX(), 0.0);
        assertEquals(expectedUndistorted.getInhomY(), actualUndistorted.getInhomY(), 0.0);
    }

    private static void assertDistort(final RationalDistortion distortion, final double[][] values)
            throws NotSupportedException, DistortionException {
        for (final var value : values) {
            final var distorted = distortion.distort(new InhomogeneousPoint2D(value[0], value[1]));

            assertEquals(value[2], distorted.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(value[3], distorted.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    private static void assertUndistort(final RationalDistortion distortion, final double[][] values)
            throws NotSupportedException, DistortionException {
        for (final var value : values) {
            final var undistorted = distortion.undistort(new InhomogeneousPoint2D(value[2], value[3]));

            assertEquals(value[0], undistorted.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(value[1], undistorted.getInhomY(), ABSOLUTE_ERROR);
        }
    }
}
