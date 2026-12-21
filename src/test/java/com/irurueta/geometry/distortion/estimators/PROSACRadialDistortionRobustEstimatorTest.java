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
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class PROSACRadialDistortionRobustEstimatorTest implements RadialDistortionRobustEstimatorListener {

    // seed used to make the sampling of the estimators reproducible
    private static final long ESTIMATOR_SEED = 1234L;

    private static final double MIN_POINT_VALUE = -1.0;
    private static final double MAX_POINT_VALUE = 1.0;

    private static final double MIN_PARAM_VALUE = -1e-4;
    private static final double MAX_PARAM_VALUE = 1e-4;

    private static final double ABSOLUTE_ERROR = 1e-8;

    private static final int MIN_NUM_POINTS = 500;
    private static final int MAX_NUM_POINTS = 1000;

    private static final double THRESHOLD = 1e-8;

    private static final double MIN_SCORE_ERROR = -0.3;
    private static final double MAX_SCORE_ERROR = 0.3;

    private static final double STD_ERROR = 100.0;

    private static final int PERCENTAGE_OUTLIER = 20;

    private static final int TIMES = 100;

    private static final int NUM_POINTS = 500;

    private static final long SEED = 12345L;

    private static final double COEFFICIENT_ERROR = 1e-6;

    private static final double SEEDED_NOISE = 1e-6;

    private static final int NUM_OTHER_SEEDS = 5;

    private static final int NOISY_RUNS = 20;

    private int estimateStart;
    private int estimateEnd;
    private int estimateNextIteration;
    private int estimateProgressChange;

    @Override
    public void onEstimateStart(final RadialDistortionRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACRadialDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final RadialDistortionRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACRadialDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateNextIteration(final RadialDistortionRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACRadialDistortionRobustEstimator) estimator);
    }

    @Override
    public void onEstimateProgressChange(final RadialDistortionRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACRadialDistortionRobustEstimator) estimator);
    }

    @Test
    void constructor_whenNoArguments_initializesEstimator() {
        var estimator = new PROSACRadialDistortionRobustEstimator();

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenListener_initializesEstimator() {
        var estimator = new PROSACRadialDistortionRobustEstimator(this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
    }

    @Test
    void constructor_whenPoints_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACRadialDistortionRobustEstimator(emptyPoints, undistortedPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACRadialDistortionRobustEstimator(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACRadialDistortionRobustEstimator(null, undistortedPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACRadialDistortionRobustEstimator(distortedPoints, null));
    }

    @Test
    void constructor_whenPointsAndListener_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(null,
                undistortedPoints, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, this));
    }

    @Test
    void constructor_whenPointsAndCenter_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, center);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(null,
                undistortedPoints, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, center));
    }

    @Test
    void constructor_whenPointsCenterAndListener_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var center = Point2D.create();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, center, this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(
                null, undistortedPoints, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, center, this));
    }

    @Test
    void constructor_whenQualityScores_initializesEstimatorOrThrows() {
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        final var emptyScores = new double[0];
        final var center = Point2D.create();

        var estimator = new PROSACRadialDistortionRobustEstimator(qualityScores);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyScores));
    }

    @Test
    void constructor_whenQualityScoresAndListener_initializesEstimatorOrThrows() {
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        final var emptyScores = new double[0];

        var estimator = new PROSACRadialDistortionRobustEstimator(qualityScores, this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACRadialDistortionRobustEstimator(emptyScores, this));
    }

    @Test
    void constructor_whenPointsAndQualityScores_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(
                null, undistortedPoints, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                undistortedPoints, emptyScores));
    }

    @Test
    void constructor_whenPointsQualityScoresAndListener_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores,
                this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertNull(estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, qualityScores, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, qualityScores, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(
                null, undistortedPoints, qualityScores, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, qualityScores, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                undistortedPoints, emptyScores, this));
    }

    @Test
    void constructor_whenPointsQualityScoresAndCenter_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];
        final var center = Point2D.create();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores,
                center);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, qualityScores, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, qualityScores, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(
                null, undistortedPoints, qualityScores, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, qualityScores, center));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                undistortedPoints, emptyScores, center));
    }

    @Test
    void constructor_whenQualityScoresAndPointsCenterAndListener_initializesEstimatorOrThrows() {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];
        final var center = Point2D.create();

        var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores, center,
                this);

        // check correctness
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertSame(center, estimator.getDistortionCenter());
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);
        assertEquals(center.getInhomX(), estimator.getIntrinsic().getHorizontalPrincipalPoint(), 0.0);
        assertEquals(center.getInhomY(), estimator.getIntrinsic().getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getHorizontalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH,
                estimator.getIntrinsic().getVerticalFocalLength(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getIntrinsic().getSkewness(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());
        assertTrue(estimator.arePointsAvailable());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                undistortedPoints, qualityScores, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(emptyPoints,
                emptyPoints, qualityScores, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(
                null, undistortedPoints, qualityScores, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                null, qualityScores, center, this));
        assertThrows(IllegalArgumentException.class, () -> new PROSACRadialDistortionRobustEstimator(distortedPoints,
                undistortedPoints, emptyScores, center, this));
    }

    @Test
    void setThreshold_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);

        // set new value
        estimator.setThreshold(10.0);

        // check correctness
        assertEquals(10.0, estimator.getThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    @Test
    void setQualityScores_whenValid_getQualityScoresReturnsExpectedValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertNull(estimator.getQualityScores());

        // set new value
        final var qualityScores = new double[PROSACRadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS];
        estimator.setQualityScores(qualityScores);

        // check correctness
        assertSame(qualityScores, estimator.getQualityScores());

        // Force IllegalArgumentException
        final var emptyScores = new double[1];
        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(emptyScores));
    }

    @Test
    void setListener_whenValid_getListenerReturnsSameListener() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());

        // Set new value
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setProgressDelta_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertNull(estimator.getSeed());

        // set new value
        estimator.setProgressDelta(0.5f);

        // check correctness
        assertEquals(0.5, estimator.getProgressDelta(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    @Test
    void setConfidence_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);

        // set new value
        estimator.setConfidence(0.75);

        // check correctness
        assertEquals(0.75, estimator.getConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    @Test
    void setMaxIterations_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());

        // set new value
        estimator.setMaxIterations(10);

        // check correctness
        assertEquals(10, estimator.getMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    @Test
    void setPoints_whenValidOrInvalid_updatesValueOrThrowsIllegalArgumentException() throws LockedException {
        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        for (var i = 0; i < RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS; i++) {
            distortedPoints.add(Point2D.create());
            undistortedPoints.add(Point2D.create());
        }

        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default values
        assertNull(estimator.getDistortedPoints());
        assertNull(estimator.getUndistortedPoints());
        assertFalse(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // set new value
        estimator.setPoints(distortedPoints, undistortedPoints);

        // check correctness
        assertSame(distortedPoints, estimator.getDistortedPoints());
        assertSame(undistortedPoints, estimator.getUndistortedPoints());
        assertTrue(estimator.arePointsAvailable());
        assertFalse(estimator.isReady());

        // if we set quality scores, then estimator becomes ready
        final var qualityScores = new double[distortedPoints.size()];
        estimator.setQualityScores(qualityScores);

        assertTrue(estimator.isReady());

        // clearing list makes instance not ready
        distortedPoints.clear();

        assertFalse(estimator.isReady());

        // Force IllegalArgumentException
        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(null, undistortedPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(distortedPoints, null));
    }

    @Test
    void setDistortionCenter_whenValid_getDistortionCenterReturnsSameValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertNull(estimator.getDistortionCenter());

        // set new value
        final var center = Point2D.create();
        estimator.setDistortionCenter(center);

        // check correctness
        assertSame(center, estimator.getDistortionCenter());
    }

    @Test
    void setHorizontalFocalLength_whenValid_getHorizontalFocalLengthReturnsSameValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getHorizontalFocalLength(),
                0.0);

        // set new value
        estimator.setHorizontalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, estimator.getHorizontalFocalLength(), 0.0);
    }

    @Test
    void setVerticalFocalLength_whenValid_getVerticalFocalLengthReturnsSameValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, estimator.getVerticalFocalLength(),
                0.0);

        // set new value
        estimator.setVerticalFocalLength(2.0);

        // check correctness
        assertEquals(2.0, estimator.getVerticalFocalLength(), 0.0);
    }

    @Test
    void setSkew_whenValid_getSkewReturnsSameValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, estimator.getSkew(), 0.0);

        // set new value
        estimator.setSkew(1.0);

        // check correctness
        assertEquals(1.0, estimator.getSkew(), 0.0);
    }

    @Test
    void setIntrinsic_whenValid_getIntrinsicReturnsSameValues() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        var intrinsic = estimator.getIntrinsic();

        assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, intrinsic.getHorizontalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_FOCAL_LENGTH, intrinsic.getVerticalFocalLength(),
                0.0);
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_SKEW, intrinsic.getSkewness(), 0.0);

        // set new value
        intrinsic = new PinholeCameraIntrinsicParameters(2.0, 3.0,
                4.0, 5.0, 6.0);
        estimator.setIntrinsic(intrinsic);

        // check correctness
        assertEquals(4.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(5.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
        assertEquals(2.0, intrinsic.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, intrinsic.getVerticalFocalLength(), 0.0);
        assertEquals(6.0, intrinsic.getSkewness(), 0.0);

        // set again
        estimator.setIntrinsic(new InhomogeneousPoint2D(6.0, 5.0), 4.0, 3.0,
                2.0);

        // check correctness
        assertEquals(6.0, estimator.getDistortionCenter().getInhomX(), 0.0);
        assertEquals(5.0, estimator.getDistortionCenter().getInhomY(), 0.0);
        assertEquals(4.0, estimator.getHorizontalFocalLength(), 0.0);
        assertEquals(3.0, estimator.getVerticalFocalLength(), 0.0);
        assertEquals(2.0, estimator.getSkew(), 0.0);
    }

    @Test
    void setNumKParams_whenValid_getNumKParamsReturnsSameValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertEquals(RadialDistortionRobustEstimator.DEFAULT_NUM_K_PARAMS, estimator.getNumKParams());

        // set new value
        estimator.setNumKParams(3);

        // check correctness
        assertEquals(3, estimator.getNumKParams());
    }

    @Test
    void estimate_whenOutliersArePresent_returnsAccurateEstimate()
            throws NotSupportedException, LockedException, NotReadyException, RobustEstimatorException,
            DistortionException {
        final var randomizer = new UniformRandomizer();

        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            final var k1 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);
            final var k2 = randomizer.nextDouble(MIN_PARAM_VALUE, MAX_PARAM_VALUE);

            final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                    randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

            final var distortion = new RadialDistortion(k1, k2, center);

            final var nPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var distortedPointsWithError = new ArrayList<Point2D>();
            final var distortedPoints = new ArrayList<Point2D>();
            final var undistortedPoints = new ArrayList<Point2D>();
            final var qualityScores = new double[nPoints];
            Point2D distortedPoint;
            Point2D distortedPointWithError;
            Point2D undistortedPoint;
            for (var i = 0; i < nPoints; i++) {
                undistortedPoint = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE),
                        randomizer.nextDouble(MIN_POINT_VALUE, MAX_POINT_VALUE));

                distortedPoint = distortion.distort(undistortedPoint);
                final var scoreError = randomizer.nextDouble(MIN_SCORE_ERROR, MAX_SCORE_ERROR);
                qualityScores[i] = 1.0 + scoreError;
                if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                    // point is outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    distortedPointWithError = new InhomogeneousPoint2D(distortedPoint.getInhomX() + errorX,
                            distortedPoint.getInhomY() + errorY);

                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    qualityScores[i] = 1.0 / (1.0 + error) + scoreError;
                } else {
                    // point is inlier
                    distortedPointWithError = distortedPoint;
                }
                distortedPoints.add(distortedPoint);
                distortedPointsWithError.add(distortedPointWithError);
                undistortedPoints.add(undistortedPoint);
            }

            final var estimator = new PROSACRadialDistortionRobustEstimator(distortedPointsWithError, undistortedPoints,
                    qualityScores, this);

            estimator.setIntrinsic(distortion.getIntrinsic());
            estimator.setThreshold(THRESHOLD);

            assertEquals(0, estimateStart);
            assertEquals(0, estimateEnd);
            assertEquals(0, estimateNextIteration);
            assertEquals(0, estimateProgressChange);
            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            final var distortion2 = estimator.estimate();

            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertTrue(estimateNextIteration > 0);
            assertTrue(estimateProgressChange >= 0);
            reset();

            // check correctness of estimation
            assertEquals(k1, distortion2.getK1(), ABSOLUTE_ERROR);
            assertEquals(k2, distortion2.getK2(), ABSOLUTE_ERROR);
            assertEquals(center, distortion2.getCenter());

            var allValid = true;
            for (var i = 0; i < nPoints; i++) {
                if (distortedPoints.get(i).distanceTo(distortion2.distort(undistortedPoints.get(i))) > ABSOLUTE_ERROR) {
                    allValid = false;
                    break;
                }
                assertEquals(0.0,
                        distortedPoints.get(i).distanceTo(distortion2.distort(undistortedPoints.get(i))),
                        ABSOLUTE_ERROR);
            }

            if (allValid) {
                numValid++;
            }
        }

        assertTrue(numValid > 0);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() throws LockedException {
        assertTrue(RadialDistortionRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(RadialDistortionRobustEstimator.DEFAULT_KEEP_COVARIANCE);

        final var estimator = new PROSACRadialDistortionRobustEstimator();
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertNull(estimator.getInliersData());

        estimator.setResultRefined(false);
        estimator.setCovarianceKept(true);
        assertFalse(estimator.isResultRefined());
        assertTrue(estimator.isCovarianceKept());
    }

    @Test
    void estimate_whenNoCenter_recoversCoefficients() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0, 0.0);
        final var estimator = createEstimator(data, 2);

        final var result = estimator.estimate();

        assertEquals(-0.2, result.getK1(), COEFFICIENT_ERROR);
        assertEquals(0.05, result.getK2(), COEFFICIENT_ERROR);
        assertEquals(1.0, result.getHorizontalFocalLength(), 0.0);
        assertEquals(2, result.getKParams().length);
    }

    @Test
    void estimate_whenCenterIsProvided_recoversCoefficients() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var center = new InhomogeneousPoint2D(0.1, -0.05);
        final var data = generateData(new double[]{-0.2, 0.05}, center, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0,
                0.0);
        final var estimator = createEstimator(data, 2);
        estimator.setDistortionCenter(center);

        final var result = estimator.estimate();

        assertEquals(-0.2, result.getK1(), COEFFICIENT_ERROR);
        assertEquals(0.05, result.getK2(), COEFFICIENT_ERROR);
        assertEquals(center, result.getCenter());
    }

    @Test
    void estimate_whenCenterAndIntrinsicInPixels_recoversCoefficients() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var center = new InhomogeneousPoint2D(320.0, 240.0);
        final var data = generateData(new double[]{-0.2, 0.05}, center, 800.0, 820.0, 0.5, 0.0, 640.0, 0.0, 480.0,
                20.0, 0.0);
        final var estimator = createEstimator(data, 2);
        estimator.setIntrinsic(data.distortion().getIntrinsic());

        final var result = estimator.estimate();

        assertEquals(-0.2, result.getK1(), COEFFICIENT_ERROR);
        assertEquals(0.05, result.getK2(), COEFFICIENT_ERROR);
        assertEquals(center, result.getCenter());
        assertEquals(800.0, result.getHorizontalFocalLength(), 0.0);
        assertEquals(820.0, result.getVerticalFocalLength(), 0.0);
        assertEquals(0.5, result.getSkew(), 0.0);
    }

    @Test
    void estimate_whenOneCoefficient_returnsOneCoefficient() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0, 0.0);
        final var estimator = createEstimator(data, 1);

        final var result = estimator.estimate();

        assertEquals(1, result.getKParams().length);
        assertEquals(-0.2, result.getK1(), COEFFICIENT_ERROR);
    }

    @Test
    void estimate_whenThreeCoefficients_returnsThreeCoefficients() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05, -0.01}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0,
                20.0, 0.0);
        final var estimator = createEstimator(data, 3);

        final var result = estimator.estimate();

        assertEquals(3, result.getKParams().length);
        assertArrayEquals(new double[]{-0.2, 0.05, -0.01}, result.getKParams(), COEFFICIENT_ERROR);
    }

    @Test
    void isReady_whenFewerPointsThanCoefficients_returnsFalse()
            throws LockedException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05, -0.01}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0,
                0.0, 0.0);
        final var distortedPoints = new ArrayList<>(data.measuredPoints().subList(0, 2));
        final var undistortedPoints = new ArrayList<>(data.undistortedPoints().subList(0, 2));
        final var qualityScores = new double[]{1.0, 1.0};
        final var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores);

        assertTrue(estimator.isReady());

        estimator.setNumKParams(3);

        assertFalse(estimator.isReady());
        assertThrows(NotReadyException.class, estimator::estimate);

        estimator.setNumKParams(2);

        assertTrue(estimator.isReady());
    }

    @Test
    void estimate_whenIntrinsicIsInvalid_throwsRobustEstimatorExceptionAndStaysUnlocked() throws LockedException,
            RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0,
                0.0);
        final var estimator = createEstimator(data, 2);
        estimator.setHorizontalFocalLength(0.0);

        assertTrue(estimator.isReady());
        assertThrows(RobustEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());

        // the instance can be used again once the intrinsic parameters are valid
        estimator.setHorizontalFocalLength(1.0);
        assertDoesNotThrow(estimator::estimate);
    }

    @Test
    void estimate_whenRefinementIsDisabled_returnsAccurateEstimateWithoutCovariance() throws LockedException,
            NotReadyException, RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0,
                0.0);
        final var estimator = createEstimator(data, 2);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(true);

        final var result = estimator.estimate();

        assertFalse(estimator.isResultRefined());
        assertEquals(-0.2, result.getK1(), COEFFICIENT_ERROR);
        assertEquals(0.05, result.getK2(), COEFFICIENT_ERROR);
        assertNull(estimator.getCovariance());
    }

    @Test
    void estimate_whenCovarianceIsKept_returnsCovarianceOfCoefficients() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0,
                1e-4);
        final var estimator = createEstimator(data, 2);
        estimator.setThreshold(1e-3);
        estimator.setCovarianceKept(true);

        final var result = estimator.estimate();

        assertEquals(-0.2, result.getK1(), 1e-2);
        assertEquals(0.05, result.getK2(), 1e-2);
        assertNotNull(estimator.getInliersData());
        final var covariance = estimator.getCovariance();
        assertNotNull(covariance);
        assertEquals(2, covariance.getRows());
        assertEquals(2, covariance.getColumns());
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);

        // covariance is cleared on next estimation when it is no longer kept
        estimator.setCovarianceKept(false);
        estimator.estimate();
        assertNull(estimator.getCovariance());
    }

    @Test
    void estimate_whenNoisyPoints_refinementReducesAccumulatedError() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        var refinedError = 0.0;
        var notRefinedError = 0.0;
        for (var i = 0; i < NOISY_RUNS; i++) {
            final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0,
                    1e-3, 1000L + i);

            final var refined = createEstimator(data, 2);
            refined.setThreshold(3e-3);
            final var result1 = refined.estimate();
            refinedError += Math.abs(result1.getK1() + 0.2) + Math.abs(result1.getK2() - 0.05);

            final var notRefined = createEstimator(data, 2);
            notRefined.setThreshold(3e-3);
            notRefined.setResultRefined(false);
            final var result2 = notRefined.estimate();
            notRefinedError += Math.abs(result2.getK1() + 0.2) + Math.abs(result2.getK2() - 0.05);
        }

        assertTrue(refinedError < notRefinedError);
    }

    @Test
    void setComputeAndKeepInliersEnabled_whenValid_isComputeAndKeepInliersEnabledReturnsSameValue()
            throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS, estimator.isComputeAndKeepInliersEnabled());

        estimator.setComputeAndKeepInliersEnabled(!PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);

        assertEquals(!PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS, estimator.isComputeAndKeepInliersEnabled());
    }

    @Test
    void setComputeAndKeepResidualsEnabled_whenValid_isComputeAndKeepResidualsEnabledReturnsSameValue()
            throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        assertEquals(PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS, estimator.isComputeAndKeepResidualsEnabled());

        estimator.setComputeAndKeepResidualsEnabled(!PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);

        assertEquals(!PROSACRadialDistortionRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS, estimator.isComputeAndKeepResidualsEnabled());
    }

    @Test
    void estimate_whenInliersAreKeptWithoutRefinement_returnsInliersData() throws LockedException,
            NotReadyException, RobustEstimatorException, RadialDistortionException, DistortionException {
        final var data = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0, 20.0, 0.0);
        final var estimator = createEstimator(data, 2);
        estimator.setResultRefined(false);
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);

        estimator.estimate();

        assertNotNull(estimator.getInliersData());
        assertNotNull(estimator.getInliersData().getInliers());
        assertNotNull(estimator.getInliersData().getResiduals());
    }

    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACRadialDistortionRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(ESTIMATOR_SEED);

        // check correctness
        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator.getSeed());

        // reset to no seed
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    @Test
    void estimate_whenSeeded_returnsSameResult() throws LockedException, NotReadyException,
            RobustEstimatorException, RadialDistortionException, DistortionException {
        final var generated = generateData(new double[]{-0.2, 0.05}, null, 1.0, 1.0, 0.0, -1.0, 1.0, -1.0, 1.0,
                20.0, SEEDED_NOISE, SEED);
        // PROSAC always starts with the best scored samples, so a subset made of inliers there would be picked
        // whatever the seed is. Thus, the scores are inverted to make the first subsets contain outliers and the
        // result depend on the samples drawn afterwards
        final var data = new RadialDistortionTestData(generated.distortion(), generated.undistortedPoints(),
                generated.exactPoints(), generated.measuredPoints(),
                Arrays.stream(generated.qualityScores()).map(score -> 2.5 - score).toArray());


        final var estimator1 = createSeededEstimator(data, ESTIMATOR_SEED, true);
        final var estimator2 = createSeededEstimator(data, ESTIMATOR_SEED, true);

        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator1.getSeed());
        assertEquals(Long.valueOf(ESTIMATOR_SEED), estimator2.getSeed());

        // the seed is applied again at the start of each estimation
        final var result1 = estimator1.estimate();
        final var inliers1 = inliers(estimator1);
        final var result2 = estimator1.estimate();
        final var inliers2 = inliers(estimator1);
        final var result3 = estimator2.estimate();
        final var inliers3 = inliers(estimator2);

        assertArrayEquals(result1.getKParams(), result2.getKParams(), 0.0);
        assertArrayEquals(result1.getKParams(), result3.getKParams(), 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement, the result only depends on the subsets of samples picked by the seeded sampler
        final var unrefined = createSeededEstimator(data, ESTIMATOR_SEED, false).estimate();
        var anyDifferent = false;
        for (var i = 1; i <= NUM_OTHER_SEEDS && !anyDifferent; i++) {
            final var other = createSeededEstimator(data, ESTIMATOR_SEED + i, false).estimate();
            anyDifferent = !Arrays.equals(unrefined.getKParams(), other.getKParams());
        }
        assertTrue(anyDifferent);
    }

    private void reset() {
        estimateStart = estimateEnd = estimateNextIteration = estimateProgressChange = 0;
    }

    private void checkLocked(final PROSACRadialDistortionRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(0.5));
        assertThrows(LockedException.class, () -> estimator.setDistortionCenter(null));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(10));
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(0.5f));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setThreshold(0.5));
        assertThrows(LockedException.class, () -> estimator.setQualityScores(null));
        assertThrows(LockedException.class, () -> estimator.setNumKParams(3));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(false));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }

    private static RadialDistortionTestData generateData(
            final double[] kParams, final Point2D center, final double fx, final double fy, final double skew,
            final double minX, final double maxX, final double minY, final double maxY, final double outlierStd,
            final double noiseStd) throws RadialDistortionException, DistortionException {
        return generateData(kParams, center, fx, fy, skew, minX, maxX, minY, maxY, outlierStd, noiseStd, SEED);
    }

    private static RadialDistortionTestData generateData(
            final double[] kParams, final Point2D center, final double fx, final double fy, final double skew,
            final double minX, final double maxX, final double minY, final double maxY, final double outlierStd,
            final double noiseStd, final long seed) throws RadialDistortionException, DistortionException {
        final var distortion = RadialDistortionTestData.createDistortion(kParams, center, fx, fy, skew);
        return RadialDistortionTestData.generate(new Random(seed), distortion, minX, maxX, minY, maxY, NUM_POINTS,
                PERCENTAGE_OUTLIER, noiseStd, outlierStd);
    }

    private PROSACRadialDistortionRobustEstimator createEstimator(final RadialDistortionTestData data, final int numKParams)
            throws LockedException {
        final var distortedPoints = data.measuredPoints();
        final var undistortedPoints = data.undistortedPoints();
        final var qualityScores = data.qualityScores();
        final var estimator = new PROSACRadialDistortionRobustEstimator(distortedPoints, undistortedPoints, qualityScores);
        estimator.setNumKParams(numKParams);
        estimator.setThreshold(1e-5);
        return estimator;
    }

    private PROSACRadialDistortionRobustEstimator createSeededEstimator(final RadialDistortionTestData data, final long seed,
            final boolean refined) throws LockedException {
        final var estimator = createEstimator(data, 2);
        estimator.setResultRefined(refined);
        estimator.setSeed(seed);
        return estimator;
    }

    private static BitSet inliers(final PROSACRadialDistortionRobustEstimator estimator) {
        final var inliersData = estimator.getInliersData();
        return inliersData != null ? inliersData.getInliers() : null;
    }
}
