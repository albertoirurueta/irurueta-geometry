/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.SerializationHelper;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class RadialDistortionTest {

    private static final double MIN_POINT_VALUE = -1.0;
    private static final double MAX_POINT_VALUE = 1.0;

    private static final double MIN_PARAM_VALUE = -1e-4;
    private static final double MAX_PARAM_VALUE = 1e-4;

    private static final double ERROR = 1e-6;

    private static final int NUM_POINTS = 10;

    private static final int TIMES = 100;

    private static final double K1 = -0.25;
    private static final double K2 = 0.08;

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final double[][] RADIAL_UNDISTORTED = {
            {0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {-0.6, -0.4}};

    private static final double[][] RADIAL_DISTORTED = {
            {0.09877, -0.19754}, {0.28912065, 0.240933875}, {-0.41724, 0.32452}, {0.4475, -0.4475},
            {-0.5349792, -0.3566528}};

    /**
     * The offset methods read and set the radial coefficients, never writing into an array given to setKParams.
     */
    @Test
    void setParameters_whenTakenFromARange_replacesCoefficients() {
        final var shared = new double[]{0.1, 0.2};
        final var distortion = new RadialDistortion();
        assertEquals(0, distortion.getNumberOfParameters());
        distortion.parameters(new double[0], 0);
        distortion.setKParams(shared);

        distortion.setParameters(new double[]{9.0, 0.3, 0.4}, 1);

        assertArrayEquals(new double[]{0.1, 0.2}, shared);
        assertArrayEquals(new double[]{0.3, 0.4}, distortion.getParameters());
        assertEquals(2, distortion.getNumberOfParameters());
        final var result = new double[3];
        distortion.parameters(result, 1);
        assertArrayEquals(new double[]{0.0, 0.3, 0.4}, result);
    }

    /**
     * Ranges that do not fit are rejected without modifying anything.
     */
    @Test
    void setParameters_whenRangeIsInvalid_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(0.1, 0.2);
        final var array = new double[2];

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(array, 1));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null, 0));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(array, -1));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(null, 0));

        assertArrayEquals(new double[]{0.1, 0.2}, distortion.getParameters());
        assertArrayEquals(new double[2], array);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(1.0, RadialDistortion.DEFAULT_FOCAL_LENGTH, 0.0);
        assertEquals(0.0, RadialDistortion.DEFAULT_SKEW, 0.0);
        assertEquals(20, RadialDistortion.DEFAULT_MAX_ITERS);
        assertEquals(1e-5, RadialDistortion.DEFAULT_TOLERANCE, 0.0);
    }

    @Test
    void constructor_whenDefault_hasDefaultValues() {
        final var distortion = new RadialDistortion();

        assertDefaultIntrinsic(distortion);
        assertNull(distortion.getKParams());
        assertEquals(0.0, distortion.getK1(), 0.0);
        assertEquals(0.0, distortion.getK2(), 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenK1AndK2_setsParameters() {
        final var distortion = new RadialDistortion(1.0, 2.0);

        assertDefaultIntrinsic(distortion);
        assertEquals(1.0, distortion.getK1(), 0.0);
        assertEquals(2.0, distortion.getK2(), 0.0);
        assertEquals(1.0, distortion.getKParams()[0], 0.0);
        assertEquals(2.0, distortion.getKParams()[1], 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenParametersArray_setsParameters() {
        final var distortion = new RadialDistortion(new double[]{-1.0, -2.0});

        assertDefaultIntrinsic(distortion);
        assertEquals(-1.0, distortion.getK1(), 0.0);
        assertEquals(-2.0, distortion.getK2(), 0.0);
        assertEquals(-1.0, distortion.getKParams()[0], 0.0);
        assertEquals(-2.0, distortion.getKParams()[1], 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenParametersArrayIsNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new RadialDistortion((double[]) null));
    }

    @Test
    void constructor_whenK1K2AndCenter_setsParametersAndCenter() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        final var distortion = new RadialDistortion(2.0, 3.0, center);

        assertSame(center, distortion.getCenter());
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);
        assertEquals(center.getInhomX(), distortion.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), distortion.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(2.0, distortion.getK1(), 0.0);
        assertEquals(3.0, distortion.getK2(), 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenParametersArrayAndCenter_setsParametersAndCenter() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        final var distortion = new RadialDistortion(new double[]{-2.0, -3.0}, center);

        assertSame(center, distortion.getCenter());
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);
        assertEquals(-2.0, distortion.getK1(), 0.0);
        assertEquals(-3.0, distortion.getK2(), 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenParametersArrayIsNullWithCenter_throwsIllegalArgumentException() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        assertThrows(IllegalArgumentException.class, () -> new RadialDistortion(null, center));
    }

    @Test
    void constructor_whenK1K2CenterAndIntrinsic_setsAllValues() throws RadialDistortionException {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        final var distortion = new RadialDistortion(1.0, 2.0, center, 3.0, 4.0, 5.0);

        assertSame(center, distortion.getCenter());
        assertEquals(3.0, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(4.0, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(5.0, distortion.getSkew(), 0.0);
        assertEquals(center.getInhomX(), distortion.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), distortion.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(3.0, distortion.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(4.0, distortion.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(5.0, distortion.getIntrinsic().getSkewness(), 0.0);
        assertEquals(1.0, distortion.getK1(), 0.0);
        assertEquals(2.0, distortion.getK2(), 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenK1K2AndDegenerateFocalLength_throwsRadialDistortionException() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        assertThrows(RadialDistortionException.class, () -> new RadialDistortion(1.0, 2.0, center,
                0.0, 4.0, 5.0));
    }

    @Test
    void constructor_whenParametersArrayCenterAndIntrinsic_setsAllValues() throws RadialDistortionException {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        final var distortion = new RadialDistortion(new double[]{-1.0, -2.0}, center, 3.0, 4.0, 5.0);

        assertSame(center, distortion.getCenter());
        assertEquals(3.0, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(4.0, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(5.0, distortion.getSkew(), 0.0);
        assertEquals(center.getInhomX(), distortion.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), distortion.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(3.0, distortion.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(4.0, distortion.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(5.0, distortion.getIntrinsic().getSkewness(), 0.0);
        assertEquals(-1.0, distortion.getK1(), 0.0);
        assertEquals(-2.0, distortion.getK2(), 0.0);
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenParametersArrayAndDegenerateFocalLength_throwsRadialDistortionException() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        assertThrows(RadialDistortionException.class, () -> new RadialDistortion(new double[]{-1.0, -2.0}, center,
                0.0, 4.0, 5.0));
    }

    @Test
    void constructor_whenParametersArrayIsNullWithIntrinsic_throwsIllegalArgumentException() {
        final var center = new InhomogeneousPoint2D(4.0, 5.0);
        assertThrows(IllegalArgumentException.class, () -> new RadialDistortion(null, center,
                3.0, 4.0, 5.0));
    }

    @Test
    void constructor_whenPoints_estimatesParameters() throws NotSupportedException, DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var original = new RadialDistortion(k1, k2, center);

        final var undistortedPoint1 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));
        final var undistortedPoint2 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));
        final var distortedPoint1 = original.distort(undistortedPoint1);
        final var distortedPoint2 = original.distort(undistortedPoint2);

        final var distortion = new RadialDistortion(distortedPoint1, distortedPoint2, undistortedPoint1,
                undistortedPoint2, center);

        assertEquals(k1, distortion.getK1(), ERROR);
        assertEquals(k2, distortion.getK2(), ERROR);
        assertSame(center, distortion.getCenter());
        assertCommonProperties(distortion);
    }

    @Test
    void constructor_whenPoints_leavesUsableInstance() throws NotSupportedException, DistortionException {
        final var original = new RadialDistortion(K1, K2);

        final var undistortedPoint1 = new InhomogeneousPoint2D(0.1, -0.2);
        final var undistortedPoint2 = new InhomogeneousPoint2D(0.3, 0.25);
        final var distortedPoint1 = original.distort(undistortedPoint1);
        final var distortedPoint2 = original.distort(undistortedPoint2);

        final var distortion = new RadialDistortion(distortedPoint1, distortedPoint2, undistortedPoint1,
                undistortedPoint2, null);

        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);

        final var point = new InhomogeneousPoint2D(-0.45, 0.35);
        final var expected = original.distort(point);
        final var result = distort(distortion, point);
        assertEquals(expected.getInhomX(), result.getInhomX(), ERROR);
        assertEquals(expected.getInhomY(), result.getInhomY(), ERROR);
    }

    @Test
    void setFromPointsAndCenter_whenValidPoints_estimatesParameters() throws NotSupportedException,
            DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var original = new RadialDistortion(k1, k2, center);

        final var undistortedPoint1 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));
        final var undistortedPoint2 = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));
        final var distortedPoint1 = original.distort(undistortedPoint1);
        final var distortedPoint2 = original.distort(undistortedPoint2);

        final var distortion = new RadialDistortion();
        distortion.setFromPointsAndCenter(distortedPoint1, distortedPoint2, undistortedPoint1, undistortedPoint2,
                center);

        assertEquals(k1, distortion.getK1(), ERROR);
        assertEquals(k2, distortion.getK2(), ERROR);
        assertSame(center, distortion.getCenter());
        assertCommonProperties(distortion);
    }

    @Test
    void setFromPointsAndCenter_whenFocalLengthsAreNotOne_recoversParameters() throws NotSupportedException,
            DistortionException {
        final var center = new InhomogeneousPoint2D(0.2, -0.1);
        final var original = new RadialDistortion(new double[]{K1, K2}, center, 2.0, 3.0, 0.1);

        final var undistortedPoint1 = new InhomogeneousPoint2D(0.5, -0.4);
        final var undistortedPoint2 = new InhomogeneousPoint2D(-0.6, 0.7);
        final var distortedPoint1 = original.distort(undistortedPoint1);
        final var distortedPoint2 = original.distort(undistortedPoint2);

        final var distortion = new RadialDistortion();
        distortion.setHorizontalFocalLength(2.0);
        distortion.setVerticalFocalLength(3.0);
        distortion.setSkew(0.1);
        distortion.setFromPointsAndCenter(distortedPoint1, distortedPoint2, undistortedPoint1, undistortedPoint2,
                center);

        assertEquals(K1, distortion.getK1(), ERROR);
        assertEquals(K2, distortion.getK2(), ERROR);
        assertSame(center, distortion.getCenter());
        assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(0.1, distortion.getSkew(), 0.0);

        // the inverse intrinsic matrix follows the new center: distortion matches the original one
        final var point = new InhomogeneousPoint2D(0.3, 0.4);
        final var expected = original.distort(point);
        final var result = distort(distortion, point);
        assertEquals(expected.getInhomX(), result.getInhomX(), ERROR);
        assertEquals(expected.getInhomY(), result.getInhomY(), ERROR);
    }

    @Test
    void setFromPointsAndCenter_whenNoisyPoints_minimizesSumOfSquaredDistances() throws NotSupportedException,
            DistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.05);
        final var original = new RadialDistortion(new double[]{-0.2, 0.05}, center, 1.0, 1.0, 0.0);

        final var undistortedPoint1 = new InhomogeneousPoint2D(0.5, -0.4);
        final var undistortedPoint2 = new InhomogeneousPoint2D(-0.6, 0.7);
        final var exact1 = original.distort(undistortedPoint1);
        final var exact2 = original.distort(undistortedPoint2);
        final var distortedPoint1 = new InhomogeneousPoint2D(exact1.getInhomX() + 0.01, exact1.getInhomY() - 0.02);
        final var distortedPoint2 = new InhomogeneousPoint2D(exact2.getInhomX() - 0.03, exact2.getInhomY() + 0.01);

        final var distortion = new RadialDistortion();
        distortion.setFromPointsAndCenter(distortedPoint1, distortedPoint2, undistortedPoint1, undistortedPoint2,
                center);

        final var undistorted = List.<Point2D>of(undistortedPoint1, undistortedPoint2);
        final var distorted = List.<Point2D>of(distortedPoint1, distortedPoint2);
        final var k = distortion.getKParams();
        final var best = sumOfSquaredDistances(k, center, undistorted, distorted);
        final var delta = 1e-4;
        for (var i = 0; i < k.length; i++) {
            for (final var sign : new double[]{-1.0, 1.0}) {
                final var modified = k.clone();
                modified[i] += sign * delta;
                assertTrue(sumOfSquaredDistances(modified, center, undistorted, distorted) >= best);
            }
        }
    }

    @Test
    void getCenter_whenSet_returnsSameCenter() {
        final var distortion = new RadialDistortion();

        // check default value
        assertNull(distortion.getCenter());

        // set new value
        final var center = Point2D.create();
        distortion.setCenter(center);

        // check correctness
        assertSame(center, distortion.getCenter());
    }

    @Test
    void setHorizontalFocalLength_whenValid_updatesValueAndThrowsWhenZero() throws RadialDistortionException {
        final var distortion = new RadialDistortion();

        // check default value
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);

        // set new value
        distortion.setHorizontalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class, () -> distortion.setHorizontalFocalLength(0.0));
    }

    @Test
    void setVerticalFocalLength_whenValid_updatesValueAndThrowsWhenZero() throws RadialDistortionException {
        final var distortion = new RadialDistortion();

        // check default value
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);

        // set new value
        distortion.setVerticalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, distortion.getVerticalFocalLength(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class, () -> distortion.setVerticalFocalLength(0.0));
    }

    @Test
    void setSkew_whenValid_updatesValue() {
        final var distortion = new RadialDistortion();

        // check default value
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);

        // set new value
        distortion.setSkew(2.0);

        // check correctness
        assertEquals(2.0, distortion.getSkew(), 0.0);
    }

    @Test
    void setIntrinsic_whenValid_updatesValuesAndThrowsWhenDegenerate() throws RadialDistortionException {
        final var distortion = new RadialDistortion();

        // check default value
        assertNull(distortion.getCenter());
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);

        // set new value
        final var center = Point2D.create();
        distortion.setIntrinsic(center, 2.0, 3.0, 4.0);

        // check correctness
        assertSame(center, distortion.getCenter());
        assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(4.0, distortion.getSkew(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class,
                () -> distortion.setIntrinsic(center, 0.0, 0.0, 4.0));
    }

    @Test
    void setK1_whenNoParameters_setsK1() {
        final var distortion = new RadialDistortion();

        // check default value
        assertEquals(0.0, distortion.getK1(), 0.0);

        // set new value
        distortion.setK1(1.0);

        // check correctness
        assertEquals(1.0, distortion.getK1(), 0.0);
    }

    @Test
    void setK2_whenNoParameters_setsK2() {
        final var distortion = new RadialDistortion();

        // check default value
        assertEquals(0.0, distortion.getK2(), 0.0);

        // set new value
        distortion.setK2(2.0);

        // check correctness
        assertEquals(2.0, distortion.getK2(), 0.0);
    }

    @Test
    void setKParams_whenSet_returnsSameArray() {
        final var distortion = new RadialDistortion();

        // check default value
        assertNull(distortion.getKParams());
        assertEquals(0.0, distortion.getK1(), 0.0);
        assertEquals(0.0, distortion.getK2(), 0.0);

        // set new values
        final var kParams = new double[]{1.0, 2.0, 3.0};
        distortion.setKParams(kParams);

        // check correctness
        assertSame(kParams, distortion.getKParams());
        assertEquals(1.0, distortion.getK1(), 0.0);
        assertEquals(2.0, distortion.getK2(), 0.0);
    }

    @Test
    void distortUndistort_whenSinglePoint_returnsOriginalPoint() throws NotSupportedException, DistortionException {
        for (var j = 0; j < TIMES; j++) {
            final var randomizer = new UniformRandomizer();

            final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
            final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

            final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

            final var distorted = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

            final var distortion = new RadialDistortion(k1, k2, center);

            final var undistorted = distortion.undistort(distorted);
            final var distorted2 = distortion.distort(undistorted);

            assertEquals(0.0, distorted.distanceTo(distorted2), ERROR);
        }
    }

    @Test
    void distortUndistort_whenPointList_returnsOriginalPoints() throws NotSupportedException, DistortionException {
        for (var j = 0; j < TIMES; j++) {
            final var randomizer = new UniformRandomizer();

            final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
            final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

            final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

            final var distortion = new RadialDistortion(k1, k2, center);

            final var distortedPoints = new ArrayList<Point2D>();
            final var undistortedPoints = new ArrayList<Point2D>();
            List<Point2D> distortedPoints2;
            Point2D distortedPoint;
            for (var i = 0; i < NUM_POINTS; i++) {
                distortedPoint = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                        randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

                distortedPoints.add(distortedPoint);
                undistortedPoints.add(distortion.undistort(distortedPoint));
            }

            distortedPoints2 = distortion.distort(undistortedPoints);

            for (var i = 0; i < NUM_POINTS; i++) {
                assertEquals(0.0, distortedPoints.get(i).distanceTo(distortedPoints2.get(i)), ERROR);
            }
        }
    }

    @Test
    void distort_whenSinglePoint_returnsExpectedPoint() throws NotSupportedException, DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var undistorted = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var distortion = new RadialDistortion(k1, k2, center);

        final var distorted1 = distortion.distort(undistorted);
        final var distorted2 = Point2D.create();
        distortion.distort(undistorted, distorted2);

        assertEquals(distorted1, distorted2);

        final var xu = undistorted.getInhomX();
        final var yu = undistorted.getInhomY();
        final var xc = center.getInhomX();
        final var yc = center.getInhomY();
        final var diffX = xu - xc;
        final var diffY = yu - yc;
        final var r2 = diffX * diffX + diffY * diffY;
        final var r4 = r2 * r2;
        final var factor = 1.0 + (k1 * r2) + (k2 * r4);
        final var xd = xc + diffX * factor;
        final var yd = yc + diffY * factor;

        assertEquals(xd, distorted1.getInhomX(), ERROR);
        assertEquals(yd, distorted1.getInhomY(), ERROR);
    }

    @Test
    void distort_whenPointList_returnsExpectedPoints() throws NotSupportedException, DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var distortion = new RadialDistortion(k1, k2, center);

        final var undistortedPoints = new ArrayList<Point2D>();
        final var distortedPoints1 = new ArrayList<Point2D>();
        final List<Point2D> distortedPoints2;
        Point2D undistortedPoint;
        Point2D distortedPoint1;
        Point2D distortedPoint2;
        for (var i = 0; i < NUM_POINTS; i++) {
            undistortedPoint = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));
            undistortedPoints.add(undistortedPoint);
            distortedPoints1.add(Point2D.create());
        }

        // distort
        distortion.distort(undistortedPoints, distortedPoints1);
        distortedPoints2 = distortion.distort(undistortedPoints);

        assertEquals(NUM_POINTS, distortedPoints1.size());
        assertEquals(NUM_POINTS, distortedPoints2.size());
        for (var i = 0; i < NUM_POINTS; i++) {
            undistortedPoint = undistortedPoints.get(i);
            distortedPoint1 = distortedPoints1.get(i);
            distortedPoint2 = distortedPoints2.get(i);

            assertEquals(distortedPoint1, distortedPoint2);

            final var xu = undistortedPoint.getInhomX();
            final var yu = undistortedPoint.getInhomY();
            final var xc = center.getInhomX();
            final var yc = center.getInhomY();
            final var diffX = xu - xc;
            final var diffY = yu - yc;
            final var r2 = diffX * diffX + diffY * diffY;
            final var r4 = r2 * r2;
            final var factor = 1.0 + (k1 * r2) + (k2 * r4);
            final var xd = xc + diffX * factor;
            final var yd = yc + diffY * factor;

            assertEquals(xd, distortedPoint1.getInhomX(), ERROR);
            assertEquals(yd, distortedPoint1.getInhomY(), ERROR);
        }
    }

    @Test
    void distort_whenAppendixRadialValues_matchesColmap() throws NotSupportedException, DistortionException {
        // Reference values: COLMAP 3.13.0 RADIAL camera model, k1 = -0.25, k2 = 0.08, focal length 1, center 0
        final var distortion = new RadialDistortion(K1, K2);

        for (var i = 0; i < RADIAL_UNDISTORTED.length; i++) {
            final var result = distortion.distort(new InhomogeneousPoint2D(RADIAL_UNDISTORTED[i][0],
                    RADIAL_UNDISTORTED[i][1]));

            assertEquals(RADIAL_DISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(RADIAL_DISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenAppendixRadialValuesAndHighAccuracy_matchesColmap() throws NotSupportedException,
            DistortionException {
        // Reference values: COLMAP 3.13.0 RADIAL camera model, k1 = -0.25, k2 = 0.08, focal length 1, center 0
        final var distortion = new RadialDistortion(K1, K2);

        for (var i = 0; i < RADIAL_UNDISTORTED.length; i++) {
            final var result = Point2D.create();
            distortion.undistort(new InhomogeneousPoint2D(RADIAL_DISTORTED[i][0], RADIAL_DISTORTED[i][1]), result,
                    200, 1e-14);

            assertEquals(RADIAL_UNDISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(RADIAL_UNDISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenInvalidIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(K1, K2);
        final var distorted = new InhomogeneousPoint2D(0.1, 0.2);
        final var undistorted = Point2D.create();

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(distorted, undistorted, 0, 1e-5));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(distorted, undistorted, 1, 0.0));
    }

    @Test
    void setK1_whenParametersExist_keepsOtherParameters() {
        final var distortion = new RadialDistortion(new double[]{1.0, 2.0, 3.0});

        distortion.setK1(-4.0);

        assertArrayEquals(new double[]{-4.0, 2.0, 3.0}, distortion.getKParams(), 0.0);
    }

    @Test
    void getParameters_whenNoParameters_returnsEmptyArray() {
        final var distortion = new RadialDistortion();

        assertArrayEquals(new double[0], distortion.getParameters(), 0.0);
    }

    @Test
    void getParameters_whenParametersExist_returnsCopy() {
        final var distortion = new RadialDistortion(new double[]{1.0, 2.0, 3.0});

        final var parameters = distortion.getParameters();

        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, parameters, 0.0);
        parameters[0] = 10.0;
        assertEquals(1.0, distortion.getK1(), 0.0);
        assertNotSame(parameters, distortion.getParameters());
    }

    @Test
    void setParameters_whenValid_setsCopyOfParameters() {
        final var distortion = new RadialDistortion();
        final var parameters = new double[]{-1.0, 0.5, 2.0};

        distortion.setParameters(parameters);

        assertArrayEquals(parameters, distortion.getParameters(), 0.0);
        assertNotSame(parameters, distortion.getKParams());
    }

    @Test
    void setParameters_whenNull_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion();

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
    }

    @Test
    void closedForm_whenRadialDistortion_distortIsClosedFormAndUndistortIsNot() {
        final var distortion = new RadialDistortion();

        assertTrue(distortion.isDistortClosedForm());
        assertFalse(distortion.isUndistortClosedForm());
    }

    @Test
    void serializeDeserialize_whenRadialDistortion_preservesValues()
            throws DistortionException, IOException, ClassNotFoundException {
        final var distortion1 = new RadialDistortion();

        // set new values
        final var center = new InhomogeneousPoint2D();
        distortion1.setCenter(center);
        distortion1.setHorizontalFocalLength(0.5);
        distortion1.setVerticalFocalLength(0.4);
        distortion1.setSkew(1e-3);
        distortion1.setK1(1.0);
        distortion1.setK2(0.5);

        // check
        assertSame(center, distortion1.getCenter());
        assertEquals(0.5, distortion1.getHorizontalFocalLength(), 0.0);
        assertEquals(0.4, distortion1.getVerticalFocalLength(), 0.0);
        assertEquals(1e-3, distortion1.getSkew(), 0.0);
        assertEquals(1.0, distortion1.getK1(), 0.0);
        assertEquals(0.5, distortion1.getK2(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<RadialDistortion>deserialize(bytes);

        // check
        assertEquals(distortion1.getCenter(), distortion2.getCenter());
        assertEquals(distortion1.getHorizontalFocalLength(), distortion2.getHorizontalFocalLength(), 0.0);
        assertEquals(distortion1.getVerticalFocalLength(), distortion2.getVerticalFocalLength(), 0.0);
        assertEquals(distortion1.getSkew(), distortion2.getSkew(), 0.0);
        assertEquals(distortion1.getK1(), distortion2.getK1(), 0.0);
        assertEquals(distortion1.getK2(), distortion2.getK2(), 0.0);
    }

    @Test
    void isUndistortedPointValid_whenDistortedPointIsBeyondFold_returnsFalse() throws DistortionException {
        final var distortion = new RadialDistortion(new double[]{-0.3});
        final var distorted = new InhomogeneousPoint2D(0.8, 0.0);
        final var undistorted = new InhomogeneousPoint2D();
        distortion.undistort(distorted, undistorted);

        // the maximum distorted radius is 0.703, so there is no right point
        assertEquals(-0.194, undistorted.getInhomX(), 1e-3);
        assertFalse(distortion.isUndistortedPointValid(distorted, undistorted, 1e-3));
    }

    @Test
    void isUndistortedPointValid_whenPointIsBeyondFoldAndMapsToSameDistortedPoint_returnsFalse()
            throws DistortionException {
        final var distortion = new RadialDistortion(new double[]{-0.3});
        final var outer = new InhomogeneousPoint2D(1.5, 0.0);
        final var distorted = distort(distortion, outer);

        // the outer point does distort to the distorted one, but it is beyond the fold
        assertEquals(0.4875, distorted.getInhomX(), ABSOLUTE_ERROR);
        assertFalse(distortion.isUndistortedPointValid(distorted, outer, 1e-9));

        // the point before the fold is the right one
        final var inner = new InhomogeneousPoint2D();
        distortion.undistort(distorted, inner, 200, 1e-14);
        assertTrue(inner.getInhomX() < 1.0);
        assertTrue(distortion.isUndistortedPointValid(distorted, inner, 1e-6));
    }

    @Test
    void isUndistortedPointValid_whenFixedPointIterationDiverges_returnsFalse() throws DistortionException {
        final var distortion = new RadialDistortion(new double[]{0.5});
        final var distorted = distort(distortion, new InhomogeneousPoint2D(1.5, 0.0));
        final var undistorted = new InhomogeneousPoint2D();
        distortion.undistort(distorted, undistorted);

        assertEquals(2.36, undistorted.getInhomX(), 1e-2);
        assertFalse(distortion.isUndistortedPointValid(distorted, undistorted, 1e-3));
    }

    @Test
    void isUndistortedPointValid_whenPointIsRight_returnsTrue() throws DistortionException {
        final var distortion = new RadialDistortion(K1, K2);
        final var undistorted = new InhomogeneousPoint2D(0.3, -0.2);
        final var distorted = distort(distortion, undistorted);

        assertTrue(distortion.isUndistortedPointValid(distorted, undistorted, 1e-9));

        final var result = new InhomogeneousPoint2D();
        distortion.undistort(distorted, result, 200, 1e-14);
        assertTrue(distortion.isUndistortedPointValid(distorted, result, 1e-6));

        // a different point is not valid
        assertFalse(distortion.isUndistortedPointValid(distorted, new InhomogeneousPoint2D(0.35, -0.2), 1e-6));
    }

    @Test
    void isUndistortedPointValid_whenPixelsAndDefaultIntrinsics_returnsExpectedResult() throws DistortionException {
        // focal length is 1, so the normalised radius is the one in pixels. The fold is at 1 / sqrt(3e-7) = 1826
        final var distortion = new RadialDistortion(-1e-7, 0.0);

        for (final var x : new double[]{200.0, 300.0, 1000.0, 1800.0}) {
            final var undistorted = new InhomogeneousPoint2D(x, 0.0);
            assertTrue(distortion.isUndistortedPointValid(distort(distortion, undistorted), undistorted, 1e-6));
        }
        for (final var x : new double[]{1850.0, 2500.0}) {
            final var undistorted = new InhomogeneousPoint2D(x, 0.0);
            assertFalse(distortion.isUndistortedPointValid(distort(distortion, undistorted), undistorted, 1e-6));
        }
    }

    @Test
    void isUndistortedPointValid_whenIntrinsicsCenterAndSkewAreSet_returnsExpectedResult()
            throws RadialDistortionException, DistortionException {
        final var center = new InhomogeneousPoint2D(320.0, 240.0);
        final var distortion = new RadialDistortion(new double[]{-0.1, 0.02}, center, 800.0, 820.0, 2.0);
        final var undistorted = new InhomogeneousPoint2D(420.0, 310.0);
        final var distorted = distort(distortion, undistorted);

        assertTrue(distortion.isUndistortedPointValid(distorted, undistorted, 1e-6));
        assertFalse(distortion.isUndistortedPointValid(distorted, new InhomogeneousPoint2D(425.0, 310.0), 1e-6));

        // with k1 = -0.1 the fold is at a normalised radius of 1.83, and this point is at about 3.1
        final var folded = new RadialDistortion(new double[]{-0.1}, center, 800.0, 820.0, 2.0);
        final var far = new InhomogeneousPoint2D(2800.0, 320.0);
        assertFalse(folded.isUndistortedPointValid(distort(folded, far), far, 1e-6));
        assertTrue(folded.isUndistortedPointValid(distort(folded, undistorted), undistorted, 1e-6));
    }

    @Test
    void isUndistortedPointValid_whenThereAreNoParameters_returnsExpectedResult() {
        final var distortion = new RadialDistortion();
        final var point = new InhomogeneousPoint2D(0.4, 0.1);

        assertTrue(distortion.isUndistortedPointValid(new InhomogeneousPoint2D(0.4, 0.1), point, 1e-9));
        assertFalse(distortion.isUndistortedPointValid(new InhomogeneousPoint2D(0.5, 0.1), point, 1e-9));
    }

    @Test
    void isUndistortedPointValid_whenValuesAreNotFinite_returnsFalse() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var nan = new InhomogeneousPoint2D(Double.NaN, 0.0);
        final var infinite = new InhomogeneousPoint2D(0.0, Double.POSITIVE_INFINITY);

        assertFalse(distortion.isUndistortedPointValid(nan, point, 1e-6));
        assertFalse(distortion.isUndistortedPointValid(infinite, point, 1e-6));
        assertFalse(distortion.isUndistortedPointValid(point, nan, 1e-6));
        assertFalse(distortion.isUndistortedPointValid(point, infinite, 1e-6));
    }

    @Test
    void isUndistortedPointValid_whenToleranceIsNotPositive_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(0.3, -0.2);

        assertThrows(IllegalArgumentException.class, () -> distortion.isUndistortedPointValid(point, point, 0.0));
        assertThrows(IllegalArgumentException.class, () -> distortion.isUndistortedPointValid(point, point, -1.0));
        assertThrows(IllegalArgumentException.class,
                () -> distortion.isUndistortedPointValid(point, point, Double.NaN));
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new RadialDistortion(K1, K2);
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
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

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new RadialDistortion(K1, K2);
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var value : values) {
            for (final var point : new Point2D[]{
                    new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                final var output = new InhomogeneousPoint2D(1.0, 2.0);

                assertThrows(DistortionException.class, () -> distortion.undistort(point, output));
                assertThrows(DistortionException.class, () -> distortion.undistort(point, output, 10, 1e-6));

                assertEquals(1.0, output.getInhomX(), 0.0);
                assertEquals(2.0, output.getInhomY(), 0.0);
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point, output));
        assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void distort_whenResultOverflows_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(1e200, 0.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point, output));

        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenResultOverflows_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(1e200, 0.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenOnePlusDistortionIsZero_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new RadialDistortion(-1.0, 0.0);
        final var point = new InhomogeneousPoint2D(1.0, 0.0);
        final var output = new InhomogeneousPoint2D(3.0, 4.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

        assertEquals(3.0, output.getInhomX(), 0.0);
        assertEquals(4.0, output.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenInputAndOutputAreTheSamePoint_returnsSameResultAsDifferentPoints()
            throws DistortionException {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expected = new InhomogeneousPoint2D();
        distortion.undistort(point, expected);

        distortion.undistort(point, point);

        assertEquals(expected.getInhomX(), point.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), point.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenToleranceIsNaN_throwsIllegalArgumentException() {
        final var distortion = new RadialDistortion(K1, K2);
        final var point = new InhomogeneousPoint2D(0.3, -0.2);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 10, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 10, 0.0));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-6));
    }

    @Test
    void setIntrinsic_whenInvalidValues_throwsRadialDistortionExceptionAndKeepsValues()
            throws RadialDistortionException, DistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.2);
        final var distortion = new RadialDistortion(K1, K2, center, 2.0, 3.0, 0.5);
        final var point = new InhomogeneousPoint2D(0.4, 0.3);
        final var expected = distort(distortion, point);

        final var invalid = new double[]{0.0, Double.NaN, Double.POSITIVE_INFINITY, 1e-320};
        for (final var value : invalid) {
            assertThrows(RadialDistortionException.class,
                    () -> distortion.setIntrinsic(new InhomogeneousPoint2D(0.7, 0.8), value, 3.0, 0.0));
            assertThrows(RadialDistortionException.class,
                    () -> distortion.setIntrinsic(new InhomogeneousPoint2D(0.7, 0.8), 2.0, value, 0.0));
            assertSame(center, distortion.getCenter());
            assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
            assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
            assertEquals(0.5, distortion.getSkew(), 0.0);
            final var result = distort(distortion, point);
            assertEquals(expected.getInhomX(), result.getInhomX(), 0.0);
            assertEquals(expected.getInhomY(), result.getInhomY(), 0.0);
        }

        final var nonFinite = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var value : nonFinite) {
            assertThrows(RadialDistortionException.class,
                    () -> distortion.setIntrinsic(new InhomogeneousPoint2D(0.7, 0.8), 2.0, 3.0, value));
            assertThrows(RadialDistortionException.class,
                    () -> distortion.setIntrinsic(new InhomogeneousPoint2D(value, 0.8), 2.0, 3.0, 0.0));
            assertThrows(RadialDistortionException.class,
                    () -> distortion.setIntrinsic(new InhomogeneousPoint2D(0.7, value), 2.0, 3.0, 0.0));

            assertSame(center, distortion.getCenter());
            assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
            assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
            assertEquals(0.5, distortion.getSkew(), 0.0);
            final var result = distort(distortion, point);
            assertEquals(expected.getInhomX(), result.getInhomX(), 0.0);
            assertEquals(expected.getInhomY(), result.getInhomY(), 0.0);
        }
    }

    @Test
    void setFocalLengths_whenInvalidValues_throwRadialDistortionExceptionAndKeepValues()
            throws RadialDistortionException, DistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.2);
        final var distortion = new RadialDistortion(K1, K2, center, 2.0, 3.0, 0.5);
        final var point = new InhomogeneousPoint2D(0.4, 0.3);
        final var expected = distort(distortion, point);

        final var invalid = new double[]{0.0, Double.NaN, Double.POSITIVE_INFINITY, 1e-320};
        for (final var value : invalid) {
            assertThrows(RadialDistortionException.class, () -> distortion.setHorizontalFocalLength(value));
            assertThrows(RadialDistortionException.class, () -> distortion.setVerticalFocalLength(value));

            assertSame(center, distortion.getCenter());
            assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
            assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
            assertEquals(0.5, distortion.getSkew(), 0.0);
            final var result = distort(distortion, point);
            assertEquals(expected.getInhomX(), result.getInhomX(), 0.0);
            assertEquals(expected.getInhomY(), result.getInhomY(), 0.0);
        }
    }

    @Test
    void setIntrinsic_whenPinholeCameraIntrinsicIsNotFinite_throwsRadialDistortionExceptionAndKeepsValues()
            throws RadialDistortionException {
        final var distortion = new RadialDistortion(K1, K2);
        final var intrinsic = new PinholeCameraIntrinsicParameters(Double.NaN, 1.0, 0.0, 0.0, 0.0);

        assertThrows(RadialDistortionException.class, () -> distortion.setIntrinsic(intrinsic));

        assertNull(distortion.getCenter());
        assertEquals(1.0, distortion.getHorizontalFocalLength(), 0.0);
    }

    @Test
    void setCenter_whenNotFinite_throwsIllegalArgumentExceptionAndKeepsValues() {
        final var center = new InhomogeneousPoint2D(0.1, -0.2);
        final var distortion = new RadialDistortion(K1, K2, center);

        final var nanCenter = new InhomogeneousPoint2D(Double.NaN, 0.0);
        final var infiniteCenter = new InhomogeneousPoint2D(0.0, Double.POSITIVE_INFINITY);
        final var e1 = assertThrows(IllegalArgumentException.class, () -> distortion.setCenter(nanCenter));
        assertThrows(IllegalArgumentException.class, () -> distortion.setCenter(infiniteCenter));

        assertInstanceOf(RadialDistortionException.class, e1.getCause());
        assertSame(center, distortion.getCenter());
    }

    @Test
    void setSkew_whenNotFinite_throwsIllegalArgumentExceptionAndKeepsValues() {
        final var distortion = new RadialDistortion(K1, K2);
        distortion.setSkew(0.5);

        final var e = assertThrows(IllegalArgumentException.class, () -> distortion.setSkew(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> distortion.setSkew(Double.POSITIVE_INFINITY));

        assertInstanceOf(RadialDistortionException.class, e.getCause());
        assertEquals(0.5, distortion.getSkew(), 0.0);
    }

    @Test
    void constructor_whenCenterIsNotFinite_throwsIllegalArgumentException() {
        final var center = new InhomogeneousPoint2D(Double.NaN, 0.0);
        final var kParams = new double[]{K1, K2};

        assertThrows(IllegalArgumentException.class, () -> new RadialDistortion(K1, K2, center));
        assertThrows(IllegalArgumentException.class, () -> new RadialDistortion(kParams, center));
    }

    @Test
    void setFromPointsAndCenter_whenCenterIsNotFinite_throwsRadialDistortionExceptionAndKeepsValues()
            throws RadialDistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.2);
        final var distortion = new RadialDistortion(K1, K2, center, 2.0, 3.0, 0.5);
        final var kParams = distortion.getKParams();
        final var nanCenter = new InhomogeneousPoint2D(Double.NaN, 0.0);
        final var distorted1 = new InhomogeneousPoint2D(0.1, 0.2);
        final var distorted2 = new InhomogeneousPoint2D(0.3, 0.4);
        final var undistorted1 = new InhomogeneousPoint2D(0.11, 0.21);
        final var undistorted2 = new InhomogeneousPoint2D(0.31, 0.41);

        assertThrows(RadialDistortionException.class, () -> distortion.setFromPointsAndCenter(
                distorted1, distorted2, undistorted1, undistorted2, nanCenter));

        assertSame(kParams, distortion.getKParams());
        assertArrayEquals(new double[]{K1, K2}, distortion.getKParams(), 0.0);
        assertSame(center, distortion.getCenter());
        assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(0.5, distortion.getSkew(), 0.0);
    }

    @Test
    void isUndistortedPointValid_whenDistortOverflows_returnsFalse() {
        final var distortion = new RadialDistortion(K1, K2);
        final var distorted = new InhomogeneousPoint2D(0.5, 0.0);
        final var undistorted = new InhomogeneousPoint2D(1e200, 0.0);

        assertFalse(distortion.isUndistortedPointValid(distorted, undistorted, 1e-3));
    }

    @Test
    void copy_whenCenterAndIntrinsic_returnsEqualIndependentInstance() throws RadialDistortionException,
            DistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.2);
        final var source = new RadialDistortion(new double[]{K1, K2, 0.01}, center, 2.0, 3.0, 0.5);
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(RadialDistortion.class, copy.getClass());
        final var radialCopy = (RadialDistortion) copy;
        assertNotSame(source.getCenter(), radialCopy.getCenter());
        assertEquals(0.1, radialCopy.getCenter().getInhomX(), 0.0);
        assertEquals(-0.2, radialCopy.getCenter().getInhomY(), 0.0);
        assertNotSame(source.getKParams(), radialCopy.getKParams());
        assertArrayEquals(source.getKParams(), radialCopy.getKParams(), 0.0);
        assertEquals(2.0, radialCopy.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, radialCopy.getVerticalFocalLength(), 0.0);
        assertEquals(0.5, radialCopy.getSkew(), 0.0);
        final var point = new InhomogeneousPoint2D(0.3, 0.2);
        final var distortedSource = distort(source, point);
        final var distortedCopy = distort(radialCopy, point);
        assertEquals(distortedSource.getInhomX(), distortedCopy.getInhomX(), 0.0);
        assertEquals(distortedSource.getInhomY(), distortedCopy.getInhomY(), 0.0);

        // independence in both directions
        center.setInhomogeneousCoordinates(5.0, 6.0);
        source.getKParams()[0] = 100.0;
        assertEquals(0.1, radialCopy.getCenter().getInhomX(), 0.0);
        assertEquals(K1, radialCopy.getKParams()[0], 0.0);
        radialCopy.getCenter().setInhomogeneousCoordinates(7.0, 8.0);
        radialCopy.getKParams()[1] = 200.0;
        assertEquals(5.0, source.getCenter().getInhomX(), 0.0);
        assertEquals(K2, source.getKParams()[1], 0.0);
    }

    @Test
    void copy_whenNoParametersNorCenter_keepsThemNull() {
        final var source = new RadialDistortion();

        final var copy = source.copy();

        assertNull(source.getKParams());
        assertNull(copy.getKParams());
        assertNull(copy.getCenter());
        assertDefaultIntrinsic(copy);
        assertEquals(0, copy.getParameters().length);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws RadialDistortionException {
        final var source = new RadialDistortion(new double[]{K1, K2}, new InhomogeneousPoint2D(0.1, 0.2), 2.0,
                3.0, 0.5);

        final var copy = new RadialDistortion(source);

        assertNotSame(source.getCenter(), copy.getCenter());
        assertEquals(0.1, copy.getCenter().getInhomX(), 0.0);
        assertEquals(0.2, copy.getCenter().getInhomY(), 0.0);
        assertArrayEquals(source.getKParams(), copy.getKParams(), 0.0);
        assertEquals(2.0, copy.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, copy.getVerticalFocalLength(), 0.0);
        assertEquals(0.5, copy.getSkew(), 0.0);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new RadialDistortion((RadialDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesInverseIntrinsicAndKeepsPreviousCenterUnmodified()
            throws RadialDistortionException, DistortionException, NotSupportedException {
        final var previousCenter = new InhomogeneousPoint2D(9.0, 9.0);
        final var destination = new RadialDistortion(new double[]{0.5}, previousCenter, 1.5, 1.5, 0.0);
        final var source = new RadialDistortion(new double[]{K1, K2}, new InhomogeneousPoint2D(0.1, 0.2), 2.0, 3.0,
                0.5);

        destination.copyFrom(source);

        assertEquals(9.0, previousCenter.getInhomX(), 0.0);
        assertEquals(9.0, previousCenter.getInhomY(), 0.0);
        assertNotSame(previousCenter, destination.getCenter());
        assertArrayEquals(source.getKParams(), destination.getKParams(), 0.0);
        final var point = new InhomogeneousPoint2D(0.3, 0.2);
        final var expected = distort(source, point);
        final var actual = distort(destination, point);
        assertEquals(expected.getInhomX(), actual.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), actual.getInhomY(), 0.0);
        final var undistortedExpected = source.undistort(expected);
        final var undistortedActual = destination.undistort(actual);
        assertEquals(undistortedExpected.getInhomX(), undistortedActual.getInhomX(), 0.0);
        assertEquals(undistortedExpected.getInhomY(), undistortedActual.getInhomY(), 0.0);
    }

    @Test
    void copyFrom_whenSourceHasNoParametersNorCenter_clearsThem() throws RadialDistortionException {
        final var destination = new RadialDistortion(new double[]{K1}, new InhomogeneousPoint2D(0.1, 0.2), 2.0,
                3.0, 0.5);

        destination.copyFrom(new RadialDistortion());

        assertNull(destination.getKParams());
        assertNull(destination.getCenter());
        assertDefaultIntrinsic(destination);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState() {
        final var destination = new RadialDistortion(K1, K2);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(new BrownConradyDistortion()));
        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(new RadialSubclass()));

        assertArrayEquals(new double[]{K1, K2}, destination.getKParams(), 0.0);
        assertDefaultIntrinsic(destination);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new RadialDistortion(K1, K2);

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws RadialDistortionException {
        final var distortion = new RadialDistortion(new double[]{K1, K2}, new InhomogeneousPoint2D(0.1, 0.2), 2.0,
                3.0, 0.5);

        distortion.copyFrom(distortion);

        assertEquals(0.1, distortion.getCenter().getInhomX(), 0.0);
        assertEquals(0.2, distortion.getCenter().getInhomY(), 0.0);
        assertArrayEquals(new double[]{K1, K2}, distortion.getKParams(), 0.0);
        assertEquals(2.0, distortion.getHorizontalFocalLength(), 0.0);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() {
        final var source = new RadialDistortion(new double[]{K1, K2}, new InhomogeneousPoint2D(0.1, 0.2));
        final var result = new RadialDistortion();

        source.copyTo(result);

        assertArrayEquals(source.getKParams(), result.getKParams(), 0.0);
        assertNotSame(source.getCenter(), result.getCenter());
        assertEquals(0.1, result.getCenter().getInhomX(), 0.0);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentException() {
        final var source = new RadialDistortion(K1, K2);
        final var result = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new RadialDistortion(K1, K2);

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertDefaultIntrinsic(final RadialDistortion distortion) {
        assertNull(distortion.getCenter());
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);
        assertEquals(0.0, distortion.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, distortion.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getIntrinsic().getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getIntrinsic().getSkewness(), 0.0);
    }

    private static Point2D distort(final RadialDistortion distortion, final Point2D undistorted)
            throws DistortionException {
        final var distorted = new InhomogeneousPoint2D();
        distortion.distort(undistorted, distorted);
        return distorted;
    }

    private static void assertCommonProperties(final RadialDistortion distortion) {
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
        assertEquals(DistortionKind.BROWN_RADIAL_DISTORTION, distortion.getKind());
    }

    private static double sumOfSquaredDistances(
            final double[] kParams, final Point2D center, final List<Point2D> undistorted,
            final List<Point2D> distorted) throws NotSupportedException, DistortionException {
        final var distortion = new RadialDistortion(kParams, center, 1.0, 1.0, 0.0);
        var sum = 0.0;
        for (var i = 0; i < undistorted.size(); i++) {
            final var predicted = distortion.distort(undistorted.get(i));
            final var dx = predicted.getInhomX() - distorted.get(i).getInhomX();
            final var dy = predicted.getInhomY() - distorted.get(i).getInhomY();
            sum += dx * dx + dy * dy;
        }
        return sum;
    }

    private static class RadialSubclass extends RadialDistortion {

        private static final long serialVersionUID = 1L;
    }
}
