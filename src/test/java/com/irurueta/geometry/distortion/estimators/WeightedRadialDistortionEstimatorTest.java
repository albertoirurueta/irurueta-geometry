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
import java.util.Arrays;
import java.util.Random;

import static com.irurueta.geometry.distortion.estimators.RadialDistortionNoiseTestSupport.*;
import static org.junit.jupiter.api.Assertions.*;

class WeightedRadialDistortionEstimatorTest implements RadialDistortionEstimatorListener {

    private static final double MIN_POINT_VALUE = -2.0;
    private static final double MAX_POINT_VALUE = 2.0;

    private static final double MIN_PARAM_VALUE = -1e-3;
    private static final double MAX_PARAM_VALUE = 1e-3;

    private static final double MIN_WEIGHT_VALUE = 0.5;
    private static final double MAX_WEIGHT_VALUE = 1.0;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final int NUM_POINTS = 10;

    private int estimateStart;
    private int estimateEnd;
    private int estimationProgressChange;

    @Override
    public void onEstimateStart(final RadialDistortionEstimator estimator) {
        estimateStart++;
        testLocked((WeightedRadialDistortionEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final RadialDistortionEstimator estimator) {
        estimateEnd++;
        testLocked((WeightedRadialDistortionEstimator) estimator);
    }

    @Override
    public void onEstimationProgressChange(final RadialDistortionEstimator estimator, final float progress) {
        estimationProgressChange++;
        testLocked((WeightedRadialDistortionEstimator) estimator);
    }

    @Test
    void constructor_whenDefault_hasDefaultValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new WeightedRadialDistortionEstimator();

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
        assertNull(estimator.getWeights());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenListener_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new WeightedRadialDistortionEstimator(this);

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
        assertNull(estimator.getWeights());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortedUndistortedPoints_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var weights = new double[numPoints];
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights);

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
        assertSame(estimator.getWeights(), weights);
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        final var emptyPoints = new ArrayList<Point2D>();
        final var shortWeights = new double[1];
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedRadialDistortionEstimator(emptyPoints, undistortedPoints, weights));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedRadialDistortionEstimator(emptyPoints, emptyPoints, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(null,
                undistortedPoints, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                null, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                undistortedPoints, shortWeights));
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndListener_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var weights = new double[numPoints];
        final var shortWeights = new double[1];
        final var emptyPoints = new ArrayList<Point2D>();

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights, this);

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
        assertSame(weights, estimator.getWeights());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                undistortedPoints, weights, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                emptyPoints, weights, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(
                null, undistortedPoints, weights, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                null, weights, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                undistortedPoints, shortWeights, this));
    }

    @Test
    void constructor_whenDistortionCenter_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var center = Point2D.create();
        final var estimator = new WeightedRadialDistortionEstimator(center);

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
        assertNull(estimator.getWeights());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortionCenterAndListener_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var center = Point2D.create();

        final var estimator = new WeightedRadialDistortionEstimator(center, this);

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
        assertNull(estimator.getWeights());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndDistortionCenter_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var weights = new double[numPoints];
        final var shortWeights = new double[1];
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights, center);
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
        assertSame(weights, estimator.getWeights());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                undistortedPoints, weights, center));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                emptyPoints, weights, center));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(
                null, undistortedPoints, weights, center));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                null, weights, center));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                undistortedPoints, shortWeights, center));
    }

    @Test
    void constructor_whenDistortedUndistortedPointsAndDistortionCenterAndListener_setsExpectedValues() {
        final var numPoints = new WeightedRadialDistortionEstimator().getMinNumberOfMatchedPoints();
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < numPoints; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var weights = new double[numPoints];
        final var shortWeights = new double[1];
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights, center,
                this);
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
        assertSame(weights, estimator.getWeights());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertEquals(RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR, estimator.getType());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                undistortedPoints, weights, center, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(emptyPoints,
                emptyPoints, weights, center, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(
                null, undistortedPoints, weights, center, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                null, weights, center, this));
        assertThrows(IllegalArgumentException.class, () -> new WeightedRadialDistortionEstimator(distortedPoints,
                undistortedPoints, shortWeights, center, this));
    }

    @Test
    void setListsAndWeights_whenValidAndInvalid_updatesValuesOrThrows() throws LockedException {
        final var estimator = new WeightedRadialDistortionEstimator();

        // check default values
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getWeights());

        // set new value
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var weights = new double[estimator.getMinNumberOfMatchedPoints()];
        for (var i = 0; i < estimator.getMinNumberOfMatchedPoints(); i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        estimator.setPointsAndWeights(distortedPoints, undistortedPoints, weights);

        // check correctness
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(weights, estimator.getWeights());

        // Force IllegalArgumentException
        final var emptyPoints = new ArrayList<Point2D>();
        final var shortWeights = new double[1];
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(emptyPoints, undistortedPoints, weights));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(emptyPoints, emptyPoints, weights));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(null, undistortedPoints, weights));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(distortedPoints, null, weights));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setPointsAndWeights(distortedPoints, undistortedPoints, shortWeights));
    }

    @Test
    void areValidPointsAndWeights_whenDifferentInputs_returnsExpectedValue() {
        final var estimator = new WeightedRadialDistortionEstimator();

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var weights = new double[estimator.getMinNumberOfMatchedPoints()];
        for (var i = 0; i < estimator.getMinNumberOfMatchedPoints(); i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();

        assertTrue(estimator.areValidPointsAndWeights(distortedPoints, undistortedPoints, weights));
        assertFalse(estimator.areValidPointsAndWeights(emptyPoints, undistortedPoints, weights));
        assertFalse(estimator.areValidPointsAndWeights(distortedPoints, emptyPoints, weights));
        assertFalse(estimator.areValidPointsAndWeights(null, undistortedPoints, weights));
        assertFalse(estimator.areValidPointsAndWeights(distortedPoints, null, weights));
    }

    @Test
    void setMaxPoints_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedRadialDistortionEstimator();

        // check default value
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_MAX_POINTS, estimator.getMaxPoints());

        // set new value
        estimator.setMaxPoints(10);

        // check correctness
        assertEquals(10, estimator.getMaxPoints());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxPoints(1));
    }

    @Test
    void setSortWeightsEnabled_whenSet_updatesValue() throws LockedException {
        final var estimator = new WeightedRadialDistortionEstimator();

        // check default value
        assertEquals(WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());

        // set new value
        estimator.setSortWeightsEnabled(!WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS);

        // check correctness
        assertEquals(!WeightedRadialDistortionEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
    }

    @Test
    void setDistortionCenter_whenSet_returnsSameCenter() throws LockedException {
        final var estimator = new WeightedRadialDistortionEstimator();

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
        final var estimator = new WeightedRadialDistortionEstimator();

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
        final var estimator = new WeightedRadialDistortionEstimator();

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
        final var estimator = new WeightedRadialDistortionEstimator();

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
        final var estimator = new WeightedRadialDistortionEstimator();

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
        final var estimator = new WeightedRadialDistortionEstimator();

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
    void estimate_whenValidInput_returnsExpectedDistortion() throws NotSupportedException, LockedException, NotReadyException,
            RadialDistortionEstimatorException, DistortionException {
        final var randomizer = new UniformRandomizer();

        final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
        final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

        final var distortion = new RadialDistortion(k1, k2, center);

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var weights = new double[NUM_POINTS];
        Point2D undistortedPoint;
        for (var i = 0; i < NUM_POINTS; i++) {
            undistortedPoint = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

            undistortedPoints.add(undistortedPoint);
            distortedPoints.add(distortion.distort(undistortedPoint));
            weights[i] = randomizer.nextDouble(MIN_WEIGHT_VALUE, MAX_WEIGHT_VALUE);
        }

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights, center,
                this);

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(0, estimateStart);
        assertEquals(0, estimateEnd);
        assertEquals(0, estimationProgressChange);

        final var distortion2 = estimator.estimate();

        // check correctness
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimationProgressChange >= 0);
        reset();

        assertEquals(k1, distortion2.getK1(), ABSOLUTE_ERROR);
        assertEquals(k2, distortion2.getK2(), ABSOLUTE_ERROR);
        assertEquals(distortion2.getCenter(), center);
    }

    @Test
    void estimate_whenWeightsDiffer_trustsPointsWithLargestWeights() throws NotSupportedException, LockedException,
            NotReadyException, DistortionException, RadialDistortionEstimatorException {
        final var trusted = new RadialDistortion(-0.2, 0.0);
        final var distrusted = new RadialDistortion(0.3, 0.0);
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var weights = new double[2 * NUM_POINTS];
        for (var i = 0; i < NUM_POINTS; i++) {
            final var point = new InhomogeneousPoint2D(0.1 + 0.04 * i, 0.5 - 0.04 * i);
            undistortedPoints.add(point);
            distortedPoints.add(trusted.distort(point));
            weights[2 * i] = 1.0;

            undistortedPoints.add(point);
            distortedPoints.add(distrusted.distort(point));
            weights[2 * i + 1] = 0.01;
        }

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints, weights);
        estimator.setNumKParams(1);
        final var distortion = estimator.estimate();

        assertEquals(-0.2, distortion.getK1(), 1e-3);
    }

    @ParameterizedTest
    @CsvSource({"1, false", "2, false", "3, false", "1, true", "2, true", "3, true"})
    void estimate_whenNoisyPointsAndEqualWeights_errorIsMuchSmallerThanNoise(final int numKParams,
                                                                            final boolean pixels) throws Exception {
        final var scenario = scenario(numKParams, pixels);
        final var errors = new double[SEEDS.length];
        for (var i = 0; i < SEEDS.length; i++) {
            final var data = generate(scenario, new Random(SEEDS[i]), NOISY_POINTS, scenario.noiseStd());
            errors[i] = rmsDifference(estimate(scenario, data, equalWeights(NOISY_POINTS), NOISY_POINTS),
                    scenario.distortion(), scenario) / scenario.noiseStd();
        }

        final var ratio = median(errors);
        assertTrue(ratio < 0.2, "ratio " + ratio);
    }

    @ParameterizedTest
    @CsvSource({"1, false", "2, false", "3, false", "1, true", "2, true", "3, true"})
    void estimate_whenNoisyPointsAndEqualWeights_matchesUnweightedLeastSquaresFit(final int numKParams,
                                                                                 final boolean pixels)
            throws Exception {
        final var scenario = scenario(numKParams, pixels);
        for (final var seed : SEEDS) {
            final var data = generate(scenario, new Random(seed), NOISY_POINTS, scenario.noiseStd());
            final var estimated = estimate(scenario, data, equalWeights(NOISY_POINTS), NOISY_POINTS);
            final var fitted = refine(scenario, data.undistortedPoints(), data.measuredPoints());

            assertTrue(rmsDifference(estimated, fitted, scenario) < 0.01 * scenario.noiseStd());
        }
    }

    @ParameterizedTest
    @CsvSource({"1, false", "2, false", "3, false", "1, true", "2, true", "3, true"})
    void estimate_whenNoisyPointsAndDefaultMaxPoints_errorIsSmallerThanNoise(final int numKParams,
                                                                            final boolean pixels) throws Exception {
        final var scenario = scenario(numKParams, pixels);
        final var errors = new double[SEEDS.length];
        for (var i = 0; i < SEEDS.length; i++) {
            final var data = generate(scenario, new Random(SEEDS[i]), NOISY_POINTS, scenario.noiseStd());
            errors[i] = rmsDifference(estimate(scenario, data, equalWeights(NOISY_POINTS), -1),
                    scenario.distortion(), scenario) / scenario.noiseStd();
        }

        final var ratio = median(errors);
        assertTrue(ratio < 1.0, "ratio " + ratio);
    }

    @Test
    void estimate_whenWeightIsTwo_equalsRepeatingTheCorrespondenceFourTimes() throws Exception {
        final var scenario = scenario(2, false);
        final var data = generate(scenario, new Random(SEEDS[0]), 100, scenario.noiseStd());

        final var weights = equalWeights(100);
        weights[0] = 2.0;
        final var weighted = estimate(scenario, data, weights, 500);

        final var distorted = new ArrayList<>(data.measuredPoints());
        final var undistorted = new ArrayList<>(data.undistortedPoints());
        for (var i = 0; i < 3; i++) {
            distorted.add(data.measuredPoints().get(0));
            undistorted.add(data.undistortedPoints().get(0));
        }
        final var repeated = new WeightedRadialDistortionEstimator(distorted, undistorted,
                equalWeights(distorted.size()));
        configure(repeated, scenario);
        repeated.setMaxPoints(500);

        assertTrue(rmsDifference(weighted, repeated.estimate(), scenario) < 1e-6 * scenario.noiseStd());
    }

    @ParameterizedTest
    @CsvSource({"1e-6", "1e6"})
    void estimate_whenAllWeightsAreMultipliedByConstant_resultDoesNotChange(final double factor) throws Exception {
        final var scenario = scenario(3, true);
        final var data = generate(scenario, new Random(SEEDS[0]), 100, scenario.noiseStd());
        final var weights = new double[100];
        final var random = new Random(5L);
        for (var i = 0; i < weights.length; i++) {
            weights[i] = 0.5 + random.nextDouble();
        }
        final var scaled = Arrays.stream(weights).map(w -> w * factor).toArray();

        final var expected = estimate(scenario, data, weights, 500);
        final var actual = estimate(scenario, data, scaled, 500);

        assertTrue(rmsDifference(expected, actual, scenario) < 1e-6 * scenario.noiseStd());
    }

    @ParameterizedTest
    @CsvSource({"1", "2", "3"})
    void estimate_whenHalfOfPointsHaveTenTimesMoreNoise_inverseSigmaWeightsBeatEqualWeights(final int numKParams)
            throws Exception {
        final var scenario = scenario(numKParams, false);
        final var equalErrors = new double[SEEDS.length];
        final var sigmaErrors = new double[SEEDS.length];
        for (var i = 0; i < SEEDS.length; i++) {
            final var random = new Random(SEEDS[i]);
            final var low = generate(scenario, random, NOISY_POINTS / 2, scenario.noiseStd());
            final var high = generate(scenario, random, NOISY_POINTS / 2, 10.0 * scenario.noiseStd());
            final var distorted = new ArrayList<>(low.measuredPoints());
            distorted.addAll(high.measuredPoints());
            final var undistorted = new ArrayList<>(low.undistortedPoints());
            undistorted.addAll(high.undistortedPoints());
            final var data = new RadialDistortionTestData(scenario.distortion(), undistorted, null, distorted, null);

            final var sigmaWeights = new double[NOISY_POINTS];
            for (var j = 0; j < NOISY_POINTS; j++) {
                sigmaWeights[j] = j < NOISY_POINTS / 2 ? 1.0 / scenario.noiseStd() : 0.1 / scenario.noiseStd();
            }

            equalErrors[i] = rmsDifference(estimate(scenario, data, equalWeights(NOISY_POINTS), NOISY_POINTS),
                    scenario.distortion(), scenario) / scenario.noiseStd();
            sigmaErrors[i] = rmsDifference(estimate(scenario, data, sigmaWeights, NOISY_POINTS),
                    scenario.distortion(), scenario) / scenario.noiseStd();
        }

        assertTrue(median(sigmaErrors) < median(equalErrors));
    }

    @Test
    void estimate_whenAllWeightsAreZero_throwsRadialDistortionEstimatorException() throws Exception {
        final var scenario = scenario(2, false);
        final var data = generate(scenario, new Random(SEEDS[0]), 100, scenario.noiseStd());
        final var estimator = new WeightedRadialDistortionEstimator(data.measuredPoints(),
                data.undistortedPoints(), new double[100]);
        configure(estimator, scenario);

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

        final var estimator = new WeightedRadialDistortionEstimator(distortedPoints, undistortedPoints,
                equalWeights(NUM_POINTS));
        estimator.setIntrinsic(center, 800.0, 800.0, 0.0);

        assertThrows(RadialDistortionEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());
    }

    private static double[] equalWeights(final int n) {
        final var weights = new double[n];
        Arrays.fill(weights, 1.0);
        return weights;
    }

    private static RadialDistortion estimate(
            final Scenario scenario, final RadialDistortionTestData data, final double[] weights,
            final int maxPoints) throws Exception {
        final var estimator = new WeightedRadialDistortionEstimator(data.measuredPoints(),
                data.undistortedPoints(), weights);
        configure(estimator, scenario);
        if (maxPoints > 0) {
            estimator.setMaxPoints(maxPoints);
        }
        return estimator.estimate();
    }

    private void reset() {
        estimateStart = estimateEnd = estimationProgressChange = 0;
    }

    private static void testLocked(final WeightedRadialDistortionEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setDistortionCenter(null));
        assertThrows(LockedException.class,
                () -> estimator.setPointsAndWeights(null, null, null));
        assertThrows(LockedException.class, () -> estimator.setMaxPoints(NUM_POINTS));
        assertThrows(LockedException.class, () -> estimator.setSortWeightsEnabled(true));
    }
}
