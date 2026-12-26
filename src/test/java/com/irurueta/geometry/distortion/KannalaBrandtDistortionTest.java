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
 * Tests {@link KannalaBrandtDistortion}.
 */
class KannalaBrandtDistortionTest {

    /**
     * Coefficient k1 of the reference values.
     */
    private static final double K1 = -0.035;

    /**
     * Coefficient k2 of the reference values.
     */
    private static final double K2 = 0.012;

    /**
     * Coefficient k3 of the reference values.
     */
    private static final double K3 = -0.006;

    /**
     * Coefficient k4 of the reference values.
     */
    private static final double K4 = 0.001;

    /**
     * Number of parameters.
     */
    private static final int NUM_PARAMETERS = 4;

    /**
     * Tolerance of the reference values and round trips.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Tolerance of exact comparisons of values that are copied.
     */
    private static final double EXACT = 0.0;

    /**
     * Largest radius of the round trip grid (about 56 degrees).
     */
    private static final double MAX_RADIUS = 1.5;

    /**
     * Step of the round trip grid.
     */
    private static final double GRID_STEP = 0.25;

    /**
     * Largest coordinate of the round trip grid.
     */
    private static final double GRID_LIMIT = 1.0;

    /**
     * Angle of the point far from the optical axis, in degrees.
     */
    private static final double FAR_ANGLE_DEGREES = 80.0;

    /**
     * Direction of the point far from the optical axis, in degrees.
     */
    private static final double FAR_DIRECTION_DEGREES = 30.0;

    /**
     * Undistorted points of the reference values.
     */
    private static final double[][] UNDISTORTED = {
            {0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {-0.6, -0.4}, {1.2, 0.9}};

    /**
     * Distorted points of the reference values, generated with OpenCV 4.14.0 (cv::fisheye) and COLMAP 3.13.0
     * (OPENCV_FISHEYE), with focal length 1 and principal point 0.
     */
    private static final double[][] DISTORTED = {
            {0.09821767270589422, -0.19643534541178845}, {0.28468337750457867, 0.23723614792048225},
            {-0.40545619562641305, 0.3153548188205435}, {0.430056080254682, -0.430056080254682},
            {-0.5135021640114354, -0.3423347760076237}, {0.7648910522970499, 0.5736682892227875}};

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{-0.5, 0.02, -0.003, 0.0005};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new KannalaBrandtDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new KannalaBrandtDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getK1(), distortion.getK1());
        assertEquals(expected.getK2(), distortion.getK2());
        assertEquals(expected.getK3(), distortion.getK3());
        assertEquals(expected.getK4(), distortion.getK4());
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

    /**
     * Checks the default constructor.
     */
    @Test
    void constructor_whenDefault_hasZeroParametersAndKind() {
        final var distortion = new KannalaBrandtDistortion();

        assertArrayEquals(new double[NUM_PARAMETERS], distortion.getParameters(), EXACT);
        assertEquals(DistortionKind.KANNALA_BRANDT_DISTORTION, distortion.getKind());
        assertEquals(0.0, distortion.getK1(), EXACT);
        assertEquals(0.0, distortion.getK2(), EXACT);
        assertEquals(0.0, distortion.getK3(), EXACT);
        assertEquals(0.0, distortion.getK4(), EXACT);
    }

    /**
     * Checks the constructor with named parameters.
     */
    @Test
    void constructor_whenNamedParameters_storesParameters() {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);

        assertArrayEquals(new double[]{K1, K2, K3, K4}, distortion.getParameters(), EXACT);
        assertEquals(K1, distortion.getK1(), EXACT);
        assertEquals(K2, distortion.getK2(), EXACT);
        assertEquals(K3, distortion.getK3(), EXACT);
        assertEquals(K4, distortion.getK4(), EXACT);
        assertThrows(IllegalArgumentException.class, () -> new KannalaBrandtDistortion(Double.NaN, K2, K3, K4));
    }

    /**
     * Checks the constructor with an array, which is copied.
     */
    @Test
    void constructor_whenArray_storesCopyOfParameters() {
        final var parameters = new double[]{K1, K2, K3, K4};

        final var distortion = new KannalaBrandtDistortion(parameters);
        parameters[0] = 1.0;

        assertArrayEquals(new double[]{K1, K2, K3, K4}, distortion.getParameters(), EXACT);
        assertEquals(K1, distortion.getK1(), EXACT);
        assertEquals(K4, distortion.getK4(), EXACT);
    }

    /**
     * Checks that arrays of the wrong length, null arrays and non finite values are rejected.
     */
    @Test
    void constructor_whenInvalidArray_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new KannalaBrandtDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new KannalaBrandtDistortion(new double[NUM_PARAMETERS - 1]));
        assertThrows(IllegalArgumentException.class, () -> new KannalaBrandtDistortion(new double[NUM_PARAMETERS + 1]));
        assertThrows(IllegalArgumentException.class,
                () -> new KannalaBrandtDistortion(new double[]{K1, K2, K3, Double.POSITIVE_INFINITY}));
    }

    /**
     * Checks the setters of each parameter.
     */
    @Test
    void setters_whenValid_updateParameters() {
        final var distortion = new KannalaBrandtDistortion();

        distortion.setK1(K1);
        distortion.setK2(K2);
        distortion.setK3(K3);
        distortion.setK4(K4);

        assertEquals(K1, distortion.getK1(), EXACT);
        assertEquals(K2, distortion.getK2(), EXACT);
        assertEquals(K3, distortion.getK3(), EXACT);
        assertEquals(K4, distortion.getK4(), EXACT);
        assertArrayEquals(new double[]{K1, K2, K3, K4}, distortion.getParameters(), EXACT);
    }

    /**
     * Checks that setters reject non finite values and keep the previous value.
     */
    @Test
    void setters_whenNotFinite_throwIllegalArgumentExceptionAndKeepValue() {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);

        assertThrows(IllegalArgumentException.class, () -> distortion.setK1(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> distortion.setK2(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> distortion.setK3(Double.NEGATIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> distortion.setK4(Double.NaN));

        assertArrayEquals(new double[]{K1, K2, K3, K4}, distortion.getParameters(), EXACT);
    }

    /**
     * Checks setting parameters from an array, including wrong lengths.
     */
    @Test
    void setParameters_whenValidAndInvalidArrays_updatesOrThrows() {
        final var distortion = new KannalaBrandtDistortion();

        distortion.setParameters(new double[]{K1, K2, K3, K4});

        assertEquals(K3, distortion.getK3(), EXACT);
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[NUM_PARAMETERS - 1]));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[NUM_PARAMETERS + 1]));
        assertArrayEquals(new double[]{K1, K2, K3, K4}, distortion.getParameters(), EXACT);
    }

    /**
     * Checks that distortion is closed form and un-distortion is iterative.
     */
    @Test
    void closedFormFlags_whenQueried_distortIsClosedFormAndUndistortIsNot() {
        final var distortion = new KannalaBrandtDistortion();

        assertTrue(distortion.isDistortClosedForm());
        assertFalse(distortion.isUndistortClosedForm());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    /**
     * Checks distortion against the OpenCV and COLMAP reference values.
     */
    @Test
    void distort_whenReferencePoints_matchesOpenCvAndColmap() throws NotSupportedException, DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.distort(new InhomogeneousPoint2D(UNDISTORTED[i][0], UNDISTORTED[i][1]));

            assertEquals(DISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(DISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks un-distortion against the OpenCV and COLMAP reference values.
     */
    @Test
    void undistort_whenReferencePoints_matchesOpenCvAndColmap() throws NotSupportedException, DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);

        for (var i = 0; i < DISTORTED.length; i++) {
            final var result = distortion.undistort(new InhomogeneousPoint2D(DISTORTED[i][0], DISTORTED[i][1]));

            assertEquals(UNDISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(UNDISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that distorting and un-distorting a grid up to a radius of 1.5 recovers the points.
     */
    @Test
    void undistort_whenDistortedGridPoints_recoversUndistortedPoints() throws NotSupportedException,
            DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);
        final var steps = (int) Math.round(GRID_LIMIT / GRID_STEP);

        for (var i = -steps; i <= steps; i++) {
            for (var j = -steps; j <= steps; j++) {
                final var x = i * GRID_STEP;
                final var y = j * GRID_STEP;
                if (Math.hypot(x, y) > MAX_RADIUS) {
                    continue;
                }

                final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
                final var result = distortion.undistort(distorted);

                assertEquals(x, result.getInhomX(), ABSOLUTE_ERROR);
                assertEquals(y, result.getInhomY(), ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks a round trip of a point at 80 degrees from the optical axis.
     */
    @Test
    void undistort_whenPointAt80Degrees_recoversUndistortedPoint() throws NotSupportedException,
            DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);
        final var radius = Math.tan(Math.toRadians(FAR_ANGLE_DEGREES));
        final var direction = Math.toRadians(FAR_DIRECTION_DEGREES);
        final var x = radius * Math.cos(direction);
        final var y = radius * Math.sin(direction);

        final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
        final var result = distortion.undistort(distorted);

        assertEquals(x, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(y, result.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that zero parameters give the equidistant projection, whose distorted radius is the angle.
     */
    @Test
    void distort_whenZeroParameters_returnsEquidistantProjection() throws NotSupportedException,
            DistortionException {
        final var distortion = new KannalaBrandtDistortion();
        final var x = 0.3;
        final var y = -0.4;
        final var radius = Math.hypot(x, y);
        final var scale = Math.atan(radius) / radius;

        final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
        final var result = distortion.undistort(distorted);

        assertEquals(x * scale, distorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(y * scale, distorted.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(x, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(y, result.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the origin is mapped to the origin in both directions.
     */
    @Test
    void distortAndUndistort_whenOrigin_returnOrigin() throws NotSupportedException, DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), EXACT);
        assertEquals(0.0, distorted.getInhomY(), EXACT);
        assertEquals(0.0, undistorted.getInhomX(), EXACT);
        assertEquals(0.0, undistorted.getInhomY(), EXACT);
    }

    /**
     * Checks that a tolerance and a number of iterations can be provided, and that the latter has no effect.
     */
    @Test
    void undistort_whenExplicitToleranceAndIterations_ignoresIterations() throws NotSupportedException,
            DistortionException {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);
        final var distorted = new InhomogeneousPoint2D(DISTORTED[1][0], DISTORTED[1][1]);
        final var result = new InhomogeneousPoint2D();

        distortion.undistort(distorted, result, 1, 1e-12);

        assertEquals(UNDISTORTED[1][0], result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(UNDISTORTED[1][1], result.getInhomY(), ABSOLUTE_ERROR);
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(distorted, result, 0, 1e-12));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(distorted, result, 1, 0.0));
    }

    /**
     * Checks that a distorted radius beyond the field of view of a plane is rejected.
     */
    @Test
    void undistort_whenRadiusWithoutRootBelowHalfPi_throwsDistortionException() {
        final var distortion = new KannalaBrandtDistortion();
        final var beyond = new InhomogeneousPoint2D(1.5, 1.5);
        final var exactlyHalfPi = new InhomogeneousPoint2D(Math.PI / 2.0, 0.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(beyond));
        assertThrows(DistortionException.class, () -> distortion.undistort(exactlyHalfPi));
    }

    /**
     * Checks that points are recovered when the distorted angle decreases before 90 degrees, which is common in the
     * coefficients of narrow lenses, and that radii above its maximum are rejected.
     */
    @Test
    void undistort_whenDistortedAngleIsNotMonotonic_recoversPointsOfIncreasingRange() throws NotSupportedException,
            DistortionException {
        // the distorted angle increases up to about 54 degrees and is negative at 90 degrees
        final var distortion = new KannalaBrandtDistortion(0.1, -0.8, 1.2, -0.7);

        for (var degrees = 1; degrees <= 45; degrees++) {
            final var radius = Math.tan(Math.toRadians(degrees));
            final var undistorted = new InhomogeneousPoint2D(0.6 * radius, -0.8 * radius);

            final var result = distortion.undistort(distortion.distort(undistorted));

            assertEquals(undistorted.getInhomX(), result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(undistorted.getInhomY(), result.getInhomY(), ABSOLUTE_ERROR);
        }

        final var beyond = new InhomogeneousPoint2D(1.0, 0.0);
        assertThrows(DistortionException.class, () -> distortion.undistort(beyond));
    }

    /**
     * Checks that the image of a point beyond the fold is un-distorted to the inner point with the same image,
     * and that distorted radii above the maximum of the distorted angle are rejected.
     */
    @Test
    void undistort_whenPointBeyondFold_returnsInnerPointWithSameImage() throws NotSupportedException,
            DistortionException {
        final var distortion = new KannalaBrandtDistortion(-0.9, 0.0, 0.0, 0.0);

        final var beyondFold = new InhomogeneousPoint2D(0.8, 0.0);
        final var distorted = distortion.distort(beyondFold);
        final var result = distortion.undistort(distorted);

        assertEquals(0.5993, result.getInhomX(), 1e-4);
        assertEquals(0.0, result.getInhomY(), ABSOLUTE_ERROR);

        final var distortedAgain = distortion.distort(result);
        assertEquals(distorted.getInhomX(), distortedAgain.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(distorted.getInhomY(), distortedAgain.getInhomY(), ABSOLUTE_ERROR);

        final var aboveMaximum = new InhomogeneousPoint2D(0.5, 0.0);
        assertThrows(DistortionException.class, () -> distortion.undistort(aboveMaximum));
    }

    /**
     * Checks that non finite points are rejected in both directions.
     */
    @Test
    void distortAndUndistort_whenPointNotFinite_throwDistortionException() {
        final var distortion = new KannalaBrandtDistortion(K1, K2, K3, K4);
        final var point = new InhomogeneousPoint2D(Double.POSITIVE_INFINITY, 0.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point));
        assertThrows(DistortionException.class, () -> distortion.undistort(point));
    }

    /**
     * Checks that a distortion is serialized and deserialized keeping its parameters and behavior.
     */
    @Test
    void serialization_whenSerializedAndDeserialized_keepsParametersAndBehavior() throws IOException,
            ClassNotFoundException, NotSupportedException, DistortionException {
        final var distortion1 = new KannalaBrandtDistortion(K1, K2, K3, K4);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<KannalaBrandtDistortion>deserialize(bytes);

        assertArrayEquals(distortion1.getParameters(), distortion2.getParameters(), EXACT);
        assertEquals(DistortionKind.KANNALA_BRANDT_DISTORTION, distortion2.getKind());
        final var result = distortion2.distort(new InhomogeneousPoint2D(UNDISTORTED[0][0], UNDISTORTED[0][1]));
        assertEquals(DISTORTED[0][0], result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(DISTORTED[0][1], result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new KannalaBrandtDistortion(K1, K2, K3, K4),
                new KannalaBrandtDistortion(0.0, 0.0, 0.0, 0.0)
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
                new KannalaBrandtDistortion(K1, K2, K3, K4),
                new KannalaBrandtDistortion(0.0, 0.0, 0.0, 0.0)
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
                new KannalaBrandtDistortion(K1, K2, K3, K4),
                new KannalaBrandtDistortion(0.0, 0.0, 0.0, 0.0)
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
    void distort_whenHugePoint_returnsRightFinitePoint() throws NotSupportedException, DistortionException {
        final var distortion = new KannalaBrandtDistortion(0.0, 0.0, 0.0, 0.0);
        final var point = new InhomogeneousPoint2D(1e200, 0.0);
        final var result = new InhomogeneousPoint2D();

        distortion.distort(point, result);

        assertEquals(Math.PI / 2.0, result.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(KannalaBrandtDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{0.02, 0.001, 0.0, 0.0});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.02, 0.001, 0.0, 0.0});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});

        final var copy = new KannalaBrandtDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new KannalaBrandtDistortion((KannalaBrandtDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final var other = new KannalaBrandtDistortion(new double[]{0.02, 0.001, 0.0, 0.0});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final var expected = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final Distortion different = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final var expected = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final var result = new KannalaBrandtDistortion(new double[]{0.02, 0.001, 0.0, 0.0});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});
        final Distortion result = new BrownConradyDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new KannalaBrandtDistortion(new double[]{0.01, -0.002, 0.0005, -0.0001});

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
}
