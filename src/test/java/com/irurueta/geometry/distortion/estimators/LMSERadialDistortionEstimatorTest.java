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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Random;

import static com.irurueta.geometry.distortion.estimators.RadialDistortionNoiseTestSupport.*;
import static org.junit.jupiter.api.Assertions.*;

class LMSERadialDistortionEstimatorTest implements RadialDistortionEstimatorListener {

    private static final double MIN_POINT_VALUE = -1.0;
    private static final double MAX_POINT_VALUE = 1.0;

    private static final double MIN_PARAM_VALUE = -1e-4;
    private static final double MAX_PARAM_VALUE = 1e-4;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final int NUM_POINTS = 10;

    private int estimateStart;
    private int estimateEnd;
    private int estimationProgressChange;

    @Override
    public void onEstimateStart(final RadialDistortionEstimator estimator) {
        estimateStart++;
        testLocked((LMSERadialDistortionEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final RadialDistortionEstimator estimator) {
        estimateEnd++;
        testLocked((LMSERadialDistortionEstimator) estimator);
    }

    @Override
    public void onEstimationProgressChange(final RadialDistortionEstimator estimator, final float progress) {
        estimationProgressChange++;
        testLocked((LMSERadialDistortionEstimator) estimator);
    }

    @Test
    void constructor_whenDefault_hasDefaultValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new LMSERadialDistortionEstimator();

        // check correctness
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenListener_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new LMSERadialDistortionEstimator(this);

        // check correctness
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortedUndistortedPoints_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints);

        // check correctness
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints,
                undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(null,
                undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(distortedPoints,
                null));
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndListener_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, this);

        // check correctness
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints,
                undistortedPoints, this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints, emptyPoints,
                this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(null,
                undistortedPoints, this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(distortedPoints,
                null, this));
    }

    @Test
    void constructor_whenDistortionCenter_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var center = Point2D.create();
        final var estimator = new LMSERadialDistortionEstimator(center);

        // check correctness
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertSame(estimator.getDistortionCenter(), center);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortionCenterAndListener_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var center = Point2D.create();

        final var estimator = new LMSERadialDistortionEstimator(center, this);

        // check correctness
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndDistortionCenter_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, center);
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(estimator.getDistortionCenter(), center);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints,
                undistortedPoints, center));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints, emptyPoints,
                center));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(null,
                undistortedPoints, center));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(distortedPoints,
                null, center));
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndDistortionCenterAndListener_setsExpectedValues() {
        final var numPoints = new LMSERadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, center, this);
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        //noinspection EqualsWithItself
        assertEquals(numPoints, numPoints);
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints,
                undistortedPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(emptyPoints,
                emptyPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(null,
                undistortedPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new LMSERadialDistortionEstimator(distortedPoints,
                null, center, this));
    }

    @Test
    void setPoints_whenValidAndInvalid_updatesPointsOrThrows() throws LockedException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default values
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());

        // set new value
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < estimator.getMinNumberOfMatchedPoints(); i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        estimator.setPoints(distortedPoints, undistortedPoints);

        // check correctness
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());

        // Force IllegalArgumentException
        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(null, undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(distortedPoints, null));
    }

    @Test
    void setDistortionCenter_whenSet_returnsSameCenter() throws LockedException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default value
        assertNull(estimator.getDistortionCenter());
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);

        // set new value
        final var center = Point2D.create();
        center.setInhomogeneousCoordinates(1.0, 2.0);
        estimator.setDistortionCenter(center);

        // check correctness
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
    }

    @Test
    void setHorizontalFocalLength_whenValid_updatesValueAndThrowsWhenZero() throws LockedException, RadialDistortionException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default value
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);

        // set new value
        estimator.setHorizontalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(2.0, estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class, () -> estimator.setHorizontalFocalLength(0.0));
    }

    @Test
    void setVerticalFocalLength_whenValid_updatesValueAndThrowsWhenZero() throws LockedException, RadialDistortionException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default value
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getIntrinsic().getVerticalFocalLength(),
                0.0);

        // set new value
        estimator.setVerticalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(2.0, estimator.getIntrinsic().getVerticalFocalLength(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class, () -> estimator.setVerticalFocalLength(0.0));
    }

    @Test
    void setSkew_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default value
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);

        // set new value
        estimator.setSkew(1.0);

        // check correctness
        assertEquals(1.0, estimator.getSkew(), 0.0);
        assertEquals(1.0, estimator.getIntrinsic().getSkewness(), 0.0);
    }

    @Test
    void setIntrinsic_whenValid_updatesValuesAndThrowsWhenDegenerate() throws LockedException, RadialDistortionException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default values
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);

        // set new values
        final var center = new InhomogeneousPoint2D(1.0, 2.0);

        estimator.setIntrinsic(center, 3.0, 4.0, 5.0);

        // check correctness
        assertEquals(1.0, estimator.getDistortionCenter().getInhomX(), 0.0);
        assertEquals(2.0, estimator.getDistortionCenter().getInhomY(), 0.0);
        assertEquals(3.0, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(4.0, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(5.0, estimator.getSkew(), 0.0);

        // Force RadialDistortionException
        assertThrows(RadialDistortionException.class,
                () -> estimator.setIntrinsic(center, 0.0, 0.0, 1.0));

        // set new values
        var intrinsic = new PinholeCameraIntrinsicParameters(1.0, 2.0,
                3.0, 4.0, 5.0);
        estimator.setIntrinsic(intrinsic);

        // check correctness
        assertEquals(3.0, estimator.getDistortionCenter().getInhomX(), 0.0);
        assertEquals(4.0, estimator.getDistortionCenter().getInhomY(), 0.0);
        assertEquals(1.0, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(2.0, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(5.0, estimator.getSkew(), 0.0);

        // Force RadialDistortionException
        final var wrongIntrinsic = new PinholeCameraIntrinsicParameters(0.0, 0.0,
                3.0, 4.0, 5.0);
        assertThrows(RadialDistortionException.class, () -> estimator.setIntrinsic(wrongIntrinsic));
    }

    @Test
    void setNumKParams_whenValid_updatesValueAndMinNumberOfPoints() throws LockedException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default values
        assertEquals(RadialDistortionEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertEquals(estimator.getMinNumberOfMatchedPoints(), estimator.getNumKParams());

        // set new value
        estimator.setNumKParams(3);

        // check correctness
        assertEquals(3, estimator.getNumKParams());
        assertEquals(estimator.getMinNumberOfMatchedPoints(), estimator.getNumKParams());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setNumKParams(0));
    }

    @Test
    void setLMSESolutionAllowed_whenSet_updatesValue() throws LockedException {
        final var estimator = new LMSERadialDistortionEstimator();

        // check default value
        assertEquals(LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());

        // set new value
        estimator.setLMSESolutionAllowed(!LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION);

        // check default value
        assertEquals(!LMSERadialDistortionEstimator.DEFAULT_ALLOW_LMSE_SOLUTION, estimator.isLMSESolutionAllowed());
    }

    @Test
    void areValidPoints_whenDifferentLists_returnsExpectedValue() {
        final var estimator = new LMSERadialDistortionEstimator();

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < estimator.getMinNumberOfMatchedPoints(); i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();

        assertTrue(estimator.areValidPoints(distortedPoints, undistortedPoints));
        assertFalse(estimator.areValidPoints(emptyPoints, undistortedPoints));
        assertFalse(estimator.areValidPoints(distortedPoints, emptyPoints));
        assertFalse(estimator.areValidPoints(null, undistortedPoints));
        assertFalse(estimator.areValidPoints(distortedPoints, null));
    }

    @Test
    void estimate_whenLmseAllowedAndNotAllowed_returnsExpectedDistortion() throws NotSupportedException,
            LockedException, NotReadyException,
            RadialDistortionEstimatorException, DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var distortion = new RadialDistortion(k1, k2, center);

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        Point2D undistortedPoint;
        for (var i = 0; i < NUM_POINTS; i++) {
            undistortedPoint = new HomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE), 1.0);

            undistortedPoints.add(undistortedPoint);
            distortedPoints.add(distortion.distort(undistortedPoint));
        }

        // test estimation when LMSE is not allowed
        var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, center, this);

        assertFalse(estimator.isLMSESolutionAllowed());
        assertEquals(distortion.getCenter().getInhomX(), estimator.getDistortionCenter().getInhomX(), ABSOLUTE_ERROR);
        assertEquals(distortion.getCenter().getInhomY(), estimator.getDistortionCenter().getInhomY(), ABSOLUTE_ERROR);
        assertEquals(distortion.getHorizontalFocalLength(), estimator.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(distortion.getVerticalFocalLength(), estimator.getVerticalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(distortion.getSkew(), estimator.getSkew(), ABSOLUTE_ERROR);

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(0, estimateStart);
        assertEquals(0, estimateEnd);
        assertEquals(0, estimationProgressChange);

        var distortion2 = estimator.estimate();

        // check correctness
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimationProgressChange >= 0);
        reset();

        assertEquals(k1, distortion2.getK1(), ABSOLUTE_ERROR);
        assertEquals(k2, distortion2.getK2(), ABSOLUTE_ERROR);
        assertEquals(center, distortion2.getCenter());

        // test estimation when LMSE is allowed
        estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, center, this);
        estimator.setLMSESolutionAllowed(true);

        assertTrue(estimator.isLMSESolutionAllowed());

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(0, estimateStart);
        assertEquals(0, estimateEnd);
        assertEquals(0, estimationProgressChange);

        distortion2 = estimator.estimate();

        // check correctness
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimationProgressChange >= 0);
        reset();

        assertEquals(k1, distortion2.getK1(), ABSOLUTE_ERROR);
        assertEquals(k2, distortion2.getK2(), ABSOLUTE_ERROR);
        assertEquals(center, distortion2.getCenter());
    }

    @Test
    void estimate_whenPointsAreAlignedWithCenter_returnsExpectedDistortion() throws NotSupportedException,
            LockedException, NotReadyException, DistortionException, RadialDistortionEstimatorException {
        // the grid contains points on the axes and on the distortion center itself
        final var expected = new RadialDistortion(-0.2, 0.05);
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = -2; i <= 2; i++) {
            for (var j = -2; j <= 2; j++) {
                final var point = new InhomogeneousPoint2D(0.2 * i, 0.2 * j);
                undistortedPoints.add(point);
                distortedPoints.add(expected.distort(point));
            }
        }

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints);
        estimator.setLMSESolutionAllowed(true);
        final var distortion = estimator.estimate();

        assertEquals(-0.2, distortion.getK1(), ABSOLUTE_ERROR);
        assertEquals(0.05, distortion.getK2(), ABSOLUTE_ERROR);
    }

    @ParameterizedTest
    @CsvSource({"1, false", "2, false", "3, false", "1, true", "2, true", "3, true"})
    void estimate_whenNoisyPoints_errorIsMuchSmallerThanNoise(final int numKParams, final boolean pixels)
            throws Exception {
        final var scenario = scenario(numKParams, pixels);
        final var errors = new double[SEEDS.length];
        for (var i = 0; i < SEEDS.length; i++) {
            final var data = generate(scenario, new Random(SEEDS[i]), NOISY_POINTS, scenario.noiseStd());
            final var estimator = new LMSERadialDistortionEstimator(data.measuredPoints(), data.undistortedPoints());
            configure(estimator, scenario);
            estimator.setLMSESolutionAllowed(true);

            errors[i] = rmsDifference(estimator.estimate(), scenario.distortion(), scenario) / scenario.noiseStd();
        }

        final var ratio = median(errors);
        assertTrue(ratio < 0.2, "ratio " + ratio);
    }

    @ParameterizedTest
    @CsvSource({"1, false", "2, false", "3, false", "1, true", "2, true", "3, true"})
    void estimate_whenNoisyPoints_matchesUnweightedLeastSquaresFit(final int numKParams, final boolean pixels)
            throws Exception {
        final var scenario = scenario(numKParams, pixels);
        for (final var seed : SEEDS) {
            final var data = generate(scenario, new Random(seed), NOISY_POINTS, scenario.noiseStd());
            final var estimator = new LMSERadialDistortionEstimator(data.measuredPoints(), data.undistortedPoints());
            configure(estimator, scenario);
            estimator.setLMSESolutionAllowed(true);

            final var estimated = estimator.estimate();
            final var fitted = refine(scenario, data.undistortedPoints(), data.measuredPoints());

            assertTrue(rmsDifference(estimated, fitted, scenario) < 0.01 * scenario.noiseStd());
        }
    }

    @ParameterizedTest
    @CsvSource({"1", "2", "3"})
    void estimate_whenPixelCoordinatesWithDefaultIntrinsic_recoversExactDistortion(final int numKParams)
            throws Exception {
        // with the default focal length (1) r^2 is about 1e6, so coefficients are tiny
        final var kParams = new double[numKParams];
        var scale = 1e-6;
        for (var i = 0; i < numKParams; i++) {
            kParams[i] = (i % 2 == 0 ? -0.1 : 0.02) * scale;
            scale *= 1e-6;
        }
        final var distortion = new RadialDistortion(kParams);
        final var data = RadialDistortionTestData.generate(new Random(SEEDS[0]), distortion, -1000.0, 1000.0,
                -1000.0, 1000.0, NOISY_POINTS, 0, 0.0, 0.0);

        final var estimator = new LMSERadialDistortionEstimator(data.exactPoints(), data.undistortedPoints());
        estimator.setNumKParams(numKParams);
        estimator.setLMSESolutionAllowed(true);
        final var estimated = estimator.estimate();

        for (final var point : data.undistortedPoints()) {
            final var expected = distortion.distort(point);
            final var actual = estimated.distort(point);
            assertEquals(expected.getInhomX(), actual.getInhomX(), 1e-6);
            assertEquals(expected.getInhomY(), actual.getInhomY(), 1e-6);
        }
    }

    @Test
    void estimate_whenAllPointsAreAtDistortionCenter_throwsRadialDistortionEstimatorException() throws Exception {
        final var center = new InhomogeneousPoint2D(0.3, -0.2);
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < NOISY_POINTS; i++) {
            distortedPoints.add(new InhomogeneousPoint2D(0.3, -0.2));
            undistortedPoints.add(new InhomogeneousPoint2D(0.3, -0.2));
        }

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints, center);
        estimator.setLMSESolutionAllowed(true);

        assertThrows(RadialDistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    @Test
    void estimate_whenAllPointsAreAtSameDistanceFromCenter_throwsRadialDistortionEstimatorException()
            throws Exception {
        final var center = new InhomogeneousPoint2D(640.0, 480.0);
        final var original = new RadialDistortion(new double[]{-0.2, 0.05}, center, 800.0, 800.0, 0.0);
        final var random = new Random(SEEDS[0]);
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var angle = 0.3 * i;
            final var point = new InhomogeneousPoint2D(640.0 + 400.0 * Math.cos(angle),
                    480.0 + 400.0 * Math.sin(angle));
            final var distorted = original.distort(point);
            undistortedPoints.add(point);
            distortedPoints.add(new InhomogeneousPoint2D(distorted.getInhomX() + random.nextGaussian(),
                    distorted.getInhomY() + random.nextGaussian()));
        }

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints);
        estimator.setIntrinsic(center, 800.0, 800.0, 0.0);

        // a single distance only determines one coefficient, also for minimal subsets
        for (final var lmse : new boolean[]{false, true}) {
            estimator.setLMSESolutionAllowed(lmse);
            assertThrows(RadialDistortionEstimatorException.class, estimator::estimate);
            assertFalse(estimator.isLocked());
        }

        estimator.setNumKParams(1);
        assertEquals(1, estimator.estimate().getKParams().length);
    }

    @Test
    void estimate_whenDistancesFromCenterAreSimilarButDifferent_returnsExpectedDistortion() throws Exception {
        final var original = new RadialDistortion(-0.2, 0.05);
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var radius = i % 2 == 0 ? 0.5 : 0.5001;
            final var point = new InhomogeneousPoint2D(radius * Math.cos(0.3 * i), radius * Math.sin(0.3 * i));
            undistortedPoints.add(point);
            distortedPoints.add(original.distort(point));
        }

        final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints);
        estimator.setLMSESolutionAllowed(true);
        final var distortion = estimator.estimate();

        assertEquals(-0.2, distortion.getK1(), 1e-6);
        assertEquals(0.05, distortion.getK2(), 1e-6);
    }

    private void reset() {
        estimateStart = estimateEnd = estimationProgressChange = 0;
    }

    private static void testLocked(final LMSERadialDistortionEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setDistortionCenter(null));
        assertThrows(LockedException.class, () -> estimator.setLMSESolutionAllowed(true));
    }
}
