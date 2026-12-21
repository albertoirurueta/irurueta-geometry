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
package com.irurueta.geometry.estimators;

import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PROSACPointCorrespondenceRotation2DRobustEstimator}.
 * Randomized tests use a fixed seed, so that results are reproducible.
 * Inliers are exact point correspondences (their residual is at round-off
 * level), whereas outliers are built explicitly far away from the true output
 * points (their residual is checked to be at least {@link #MIN_OUTLIER_RESIDUAL},
 * i.e. three orders of magnitude above the default threshold), so that inliers
 * and outliers can never be confused and tests are not flaky.
 * The test class implements the estimator listener to count notified events
 * and check that the estimator is locked while estimating (as other tests of
 * this project do, since no mocking library is available).
 */
class PROSACPointCorrespondenceRotation2DRobustEstimatorTest implements Rotation2DRobustEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    private static final long SEED = 7405L;

    /**
     * Seed set to estimators to make estimations reproducible.
     */
    private static final long ESTIMATOR_SEED = 1234L;

    /**
     * Number of times randomized estimations are repeated.
     */
    private static final int TIMES = 10;

    /**
     * Number of point correspondences used in randomized estimations.
     */
    private static final int NUM_POINTS = 100;

    /**
     * Percentage of outliers in randomized estimations.
     */
    private static final int PERCENTAGE_OUTLIER = 20;

    /**
     * Total percentage.
     */
    private static final int PERCENT = 100;

    /**
     * Minimum coordinate of random points.
     */
    private static final double MIN_COORDINATE = -10.0;

    /**
     * Maximum coordinate of random points.
     */
    private static final double MAX_COORDINATE = 10.0;

    /**
     * Minimum distance between an outlier and its true output point, which is much larger than
     * the default threshold (1.0).
     */
    private static final double MIN_OUTLIER_DISTANCE = 20.0;

    /**
     * Minimum residual that every generated outlier has respect to the true rotation.
     */
    private static final double MIN_OUTLIER_RESIDUAL = 10.0;

    /**
     * Absolute error allowed for the estimated rotation, whose inliers are exact.
     */
    private static final double ERROR = 1e-6;

    /**
     * Threshold (or stop threshold), much smaller than the default one so that only exact solutions are found.
     */
    private static final double STOP_THRESHOLD = 1e-6;

    /**
     * Valid threshold to be set.
     */
    private static final double VALID_THRESHOLD = 0.5;

    /**
     * Valid progress delta to be set.
     */
    private static final float VALID_PROGRESS_DELTA = 0.5f;

    /**
     * Valid confidence to be set.
     */
    private static final double VALID_CONFIDENCE = 0.5;

    /**
     * Valid maximum number of iterations to be set.
     */
    private static final int VALID_MAX_ITERATIONS = 10;

    // seeded estimation checks
    private static final long SEED_CHECK_DATA_SEED = 7405L;

    private static final long SEED_CHECK_ESTIMATOR_SEED = 1234L;

    private static final int SEED_CHECK_SAMPLES = 200;

    private static final double SEED_CHECK_NOISE_STD = 0.05;

    private static final double SEED_CHECK_THRESHOLD = 0.15;

    /**
     * Number of events notified to the listener when estimation starts.
     */
    private int estimateStart;

    /**
     * Number of events notified to the listener when estimation ends.
     */
    private int estimateEnd;

    /**
     * Number of events notified to the listener when estimation iterates.
     */
    private int estimateNextIteration;

    /**
     * Number of events notified to the listener when estimation progress
     * changes.
     */
    private int estimateProgressChange;

    /**
     * Counts estimation start events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final Rotation2DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACPointCorrespondenceRotation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation end events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final Rotation2DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACPointCorrespondenceRotation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation iteration events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final Rotation2DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACPointCorrespondenceRotation2DRobustEstimator) estimator);
    }

    /**
     * Counts estimation progress events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final Rotation2DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACPointCorrespondenceRotation2DRobustEstimator) estimator);
    }

    /**
     * Checks that constants have their expected values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(1, PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE);
        assertEquals(PointCorrespondenceRotation2DEstimator.MINIMUM_SIZE, PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, PointCorrespondenceRotation2DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, PointCorrespondenceRotation2DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, PointCorrespondenceRotation2DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, PointCorrespondenceRotation2DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, PointCorrespondenceRotation2DRobustEstimator.MIN_ITERATIONS);
        assertTrue(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(RobustEstimatorMethod.PROMEDS, PointCorrespondenceRotation2DRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertEquals(1.0, PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACPointCorrespondenceRotation2DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    /**
     * Checks that constructor with no arguments creates an estimator where default values are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenNoArguments_setsExpectedValues() {

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with points creates an estimator where points are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenPoints_setsExpectedValues() {
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(inputPoints, outputPoints);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPoints, estimator.getInputPoints());
        assertSame(outputPoints, estimator.getOutputPoints());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listener creates an estimator where listener is set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(this);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndPoints creates an estimator where listener and points are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndPoints_setsExpectedValues() {
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(this, inputPoints, outputPoints);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPoints, estimator.getInputPoints());
        assertSame(outputPoints, estimator.getOutputPoints());
        assertNull(estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with qualityScores creates an estimator where quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with pointsAndQualityScores creates an estimator where points and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenPointsAndQualityScores_setsExpectedValues() {
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(inputPoints, outputPoints, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPoints, estimator.getInputPoints());
        assertSame(outputPoints, estimator.getOutputPoints());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndQualityScores creates an estimator where listener and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(this, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertNull(estimator.getInputPoints());
        assertNull(estimator.getOutputPoints());
        assertSame(qualityScores, estimator.getQualityScores());
        assertFalse(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerPointsAndQualityScores creates an estimator where listener, points and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerPointsAndQualityScores_setsExpectedValues() {
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(this, inputPoints, outputPoints, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation2DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertNull(estimator.getSeed());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertSame(inputPoints, estimator.getInputPoints());
        assertSame(outputPoints, estimator.getOutputPoints());
        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getInliersData());
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructors with lists of points having different sizes or
     * less than the minimum number of points throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenInvalidPoints_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var emptyPoints = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(points, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, points, emptyPoints));
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(emptyPoints, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(points, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, emptyPoints, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, points, emptyPoints, qualityScores));
    }

    /**
     * Checks that constructors with quality scores shorter than the minimum
     * size throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenQualityScoresTooShort_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var shortScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE - 1];

        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(points, points, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation2DRobustEstimator(this, points, points, shortScores));
    }

    /**
     * Checks that a valid threshold is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setThreshold(VALID_THRESHOLD);

        assertEquals(VALID_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that setting a non-positive threshold throws an
     * IllegalArgumentException.
     */
    @Test
    void setThreshold_whenNotPositive_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks that a valid progress delta is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setProgressDelta(VALID_PROGRESS_DELTA);

        assertEquals(VALID_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    /**
     * Checks that a progress delta out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks that a valid confidence is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setConfidence(VALID_CONFIDENCE);

        assertEquals(VALID_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a confidence out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks that a valid maximum number of iterations is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setMaxIterations(VALID_MAX_ITERATIONS);

        assertEquals(VALID_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a maximum number of iterations smaller than the minimum
     * throws an IllegalArgumentException.
     */
    @Test
    void setMaxIterations_whenLessThanMinimum_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that valid lists of points are stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setPoints_whenValid_updatesPoints() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();

        estimator.setPoints(inputPoints, outputPoints);

        assertSame(inputPoints, estimator.getInputPoints());
        assertSame(outputPoints, estimator.getOutputPoints());
        assertEquals(false, estimator.isReady());
    }

    /**
     * Checks that lists of points having different sizes or less than the
     * minimum number of points throw an IllegalArgumentException.
     */
    @Test
    void setPoints_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();
        final var points = createPoints();
        final var emptyPoints = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(points, emptyPoints));
    }

    /**
     * Checks that result refinement flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setResultRefined_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setResultRefined(false);

        assertFalse(estimator.isResultRefined());
    }

    /**
     * Checks that covariance keeping flag is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setCovarianceKept(true);

        assertTrue(estimator.isCovarianceKept());
    }

    /**
     * Checks that the flag to compute and keep inliers is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepInliersEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setComputeAndKeepInliersEnabled(true);

        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that the flag to compute and keep residuals is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setComputeAndKeepResidualsEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        estimator.setComputeAndKeepResidualsEnabled(true);

        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that valid quality scores are stored and make the estimator
     * ready when points are available.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setQualityScores_whenValid_updatesValueAndReadiness() throws LockedException {
        final var inputPoints = createPoints();
        final var outputPoints = createPoints();
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(inputPoints, outputPoints);
        final var qualityScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE];
        assertFalse(estimator.isReady());

        estimator.setQualityScores(qualityScores);

        assertSame(qualityScores, estimator.getQualityScores());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that quality scores shorter than the minimum size throw an
     * IllegalArgumentException.
     */
    @Test
    void setQualityScores_whenTooShort_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();
        final var shortScores = new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE - 1];

        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(shortScores));
    }

    /**
     * Checks that estimator is not ready when the number of quality scores
     * does not match the number of points.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void isReady_whenQualityScoresSizeDiffersFromPoints_returnsFalse() throws LockedException {
        final var inputPoints = createPoints();
        inputPoints.add(new HomogeneousPoint2D());
        final var outputPoints = createPoints();
        outputPoints.add(new HomogeneousPoint2D());
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(inputPoints, outputPoints);

        estimator.setQualityScores(new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE]);

        assertFalse(estimator.isReady());
    }

    /**
     * Checks that seed is null by default and can be updated.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertNull(estimator.getSeed());

        estimator.setSeed(ESTIMATOR_SEED);
        assertEquals(ESTIMATOR_SEED, estimator.getSeed());

        estimator.setSeed(null);
        assertNull(estimator.getSeed());
    }

    /**
     * Checks that estimators configured with the same seed return the same result for the same data (up to round-off),
     * both when estimating repeatedly and when using different instances.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenSeeded_returnsSameResult() throws Exception {
        final var random = new Random(SEED_CHECK_DATA_SEED);
        final var transformation = new Rotation2D(0.3);
        final var inputItems = new ArrayList<Point2D>(SEED_CHECK_SAMPLES);
        final var outputItems = new ArrayList<Point2D>(SEED_CHECK_SAMPLES);
        final var qualityScores = new double[SEED_CHECK_SAMPLES];
        for (var i = 0; i < SEED_CHECK_SAMPLES; i++) {
            final var outlier = i % 5 == 0;
            final var inputItem = new HomogeneousPoint2D(random.nextDouble() * 200.0 - 100.0,
                    random.nextDouble() * 200.0 - 100.0, 1.0);
            final var expected = new HomogeneousPoint2D();
            transformation.rotate(inputItem, expected);
            final var errorX = outlier ? 50.0 + 50.0 * random.nextDouble()
                    : SEED_CHECK_NOISE_STD * random.nextGaussian();
            final var errorY = outlier ? -50.0 - 50.0 * random.nextDouble()
                    : SEED_CHECK_NOISE_STD * random.nextGaussian();
            inputItems.add(inputItem);
            outputItems.add(new HomogeneousPoint2D(expected.getInhomX() + errorX,
                    expected.getInhomY() + errorY, 1.0));
            // noisy scores: top ranked samples include outliers, so the sampled subsets matter
            qualityScores[i] = outlier ? 0.2 + 0.7 * random.nextDouble() : 0.5 + 0.5 * random.nextDouble();
        }

        // refinement normalizes provided samples in place, so they are normalized up front to make
        // every estimation see exactly the same data
        for (final var item : inputItems) {
            item.normalize();
        }
        for (final var item : outputItems) {
            item.normalize();
        }

        final var estimatorA = createSeededEstimator(
                inputItems, outputItems, qualityScores, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result1 = toParams(estimatorA.estimate());
        final var inliers1 = estimatorA.getInliersData().getInliers();
        final var result2 = toParams(estimatorA.estimate());
        final var inliers2 = estimatorA.getInliersData().getInliers();

        final var estimatorB = createSeededEstimator(
                inputItems, outputItems, qualityScores, SEED_CHECK_ESTIMATOR_SEED, true);
        final var result3 = toParams(estimatorB.estimate());
        final var inliers3 = estimatorB.getInliersData().getInliers();

        assertArrayEquals(result1, result2, 0.0);
        assertArrayEquals(result1, result3, 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // PROSAC / PROMedS pick a single sample per subset for rotations (the minimum size is 1) and
        // that sample is the next one in quality order, so the sampled subsets (and hence the result)
        // do not depend on the seed: seed sensitivity cannot be checked for this estimator
    }

    /**
     * Checks that estimating without input data throws a NotReadyException.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks that, without refinement, the estimated rotation matches
     * the true one despite the outliers, and that every outlier is
     * discarded  and residuals are kept.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenOutliersAndNoRefinement_returnsExpectedRotationAndDiscardsOutliers() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(false);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNull(estimator.getCovariance());
            final var inliersData = estimator.getInliersData();
            assertNotNull(inliersData);
            final var inliers = inliersData.getInliers();
            final var residuals = inliersData.getResiduals();
            for (var i = 0; i < NUM_POINTS; i++) {
                final var isOutlier = data.outliers().contains(i);
                assertEquals(!isOutlier, inliers.get(i));
                if (isOutlier) {
                    assertTrue(residuals[i] >= MIN_OUTLIER_RESIDUAL);
                } else {
                    assertTrue(residuals[i] <= estimator.getThreshold());
                }
            }
            assertEquals(NUM_POINTS - data.outliers().size(), inliersData.getNumInliers());
        }
    }

    /**
     * Checks that, with refinement and covariance kept, the estimated
     * rotation matches the true one and a covariance matrix of the
     * rotation parameters is available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceKept_returnsExpectedRotationAndCovariance() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNotNull(estimator.getInliersData());
            final var covariance = estimator.getCovariance();
            assertNotNull(covariance);
            assertTrue(covariance.getRows() > 0);
            assertEquals(covariance.getRows(), covariance.getColumns());
        }
    }

    /**
     * Checks that, with refinement and without keeping covariance, the
     * estimated rotation matches the true one and no covariance is
     * available.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenRefinedAndCovarianceNotKept_returnsExpectedRotationWithoutCovariance()
            throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < TIMES; t++) {
            final var data = generateData(random);
            final var estimator = createEstimator(data);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(false);

            final var result = estimator.estimate();

            assertRotation(data.rotation(), result);
            assertNotNull(estimator.getInliersData());
            assertNull(estimator.getCovariance());
        }
    }

    /**
     * Checks that estimation does not modify provided points.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenCalled_doesNotModifyProvidedPoints() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var inputParams = toParams(data.inputPoints());
        final var outputParams = toParams(data.outputPoints());
        final var estimator = createEstimator(data);

        estimator.estimate();

        assertSameParams(inputParams, toParams(data.inputPoints()));
        assertSameParams(outputParams, toParams(data.outputPoints()));
    }

    /**
     * Checks that listener is notified of estimation start and end, and that
     * the estimator is locked while estimating and unlocked afterwards.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenListenerProvided_notifiesEventsAndLocksEstimator() throws Exception {
        final var random = new Random(SEED);
        final var data = generateData(random);
        final var estimator = createEstimator(data);
        estimator.setListener(this);
        reset();

        final var result = estimator.estimate();

        assertRotation(data.rotation(), result);
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertTrue(estimateNextIteration > 0);
        assertTrue(estimateProgressChange >= 0);
        assertFalse(estimator.isLocked());
    }

    private static PROSACPointCorrespondenceRotation2DRobustEstimator createSeededEstimator(
            final List<Point2D> inputItems, final List<Point2D> outputItems,
            final double[] qualityScores,
            final long seed, final boolean refined) throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(
                inputItems, outputItems, qualityScores);
        estimator.setThreshold(SEED_CHECK_THRESHOLD);
        estimator.setSeed(seed);
        estimator.setResultRefined(refined);
        estimator.setComputeAndKeepInliersEnabled(true);
        return estimator;
    }

    private static double[] toParams(final Rotation2D result) {
        return new double[]{result.getTheta()};
    }

    /**
     * Resets counters of listener events.
     */
    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
        estimateNextIteration = 0;
        estimateProgressChange = 0;
    }

    /**
     * Checks that every setter and the estimation method throw a
     * LockedException while provided estimator is estimating.
     *
     * @param estimator estimator being checked.
     */
    private void checkLocked(final PROSACPointCorrespondenceRotation2DRobustEstimator estimator) {
        assertTrue(estimator.isLocked());
        final var points = createPoints();
        assertThrows(LockedException.class, () -> estimator.setThreshold(VALID_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(VALID_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setConfidence(VALID_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setSeed(ESTIMATOR_SEED));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(VALID_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPoints(points, points));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertThrows(LockedException.class,
                () -> estimator.setQualityScores(new double[PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE]));
        assertThrows(LockedException.class, estimator::estimate);
    }

    /**
     * Creates an estimator for provided data.
     *
     * @param data data to estimate a rotation from.
     * @return estimator ready to start the estimation.
     */
    private static PROSACPointCorrespondenceRotation2DRobustEstimator createEstimator(final TestData data) throws LockedException {
        final var qualityScores = new double[NUM_POINTS];
        for (var i = 0; i < NUM_POINTS; i++) {
            // quality scores are unrelated to inliers/outliers, so that
            // estimation must rely on residuals to discard outliers
            qualityScores[i] = 1.0 + (i % PERCENTAGE_OUTLIER);
        }
        final var estimator = new PROSACPointCorrespondenceRotation2DRobustEstimator(data.inputPoints(), data.outputPoints(), qualityScores);
        estimator.setThreshold(STOP_THRESHOLD);
        return estimator;
    }

    /**
     * Creates a list containing the minimum number of (empty) points.
     *
     * @return list of points.
     */
    private static List<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < PointCorrespondenceRotation2DRobustEstimator.MINIMUM_SIZE; i++) {
            points.add(new HomogeneousPoint2D());
        }
        return points;
    }

    /**
     * Generates a random rotation and random point correspondences,
     * {@link #PERCENTAGE_OUTLIER} percent of them being outliers.
     *
     * @param random random generator.
     * @return generated data.
     */
    private static TestData generateData(final Random random) {
        final var rotation = new Rotation2D(uniform(random, -Math.PI, Math.PI));

        final var inputPoints = new ArrayList<Point2D>(NUM_POINTS);
        final var outputPoints = new ArrayList<Point2D>(NUM_POINTS);
        final var outliers = new HashSet<Integer>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var inputPoint = new HomogeneousPoint2D(uniform(random, MIN_COORDINATE, MAX_COORDINATE), uniform(random, MIN_COORDINATE, MAX_COORDINATE), 1.0);
            final var expectedOutputPoint = new HomogeneousPoint2D();
            // a copy is rotated, since rotation normalizes input point
            rotation.rotate(new HomogeneousPoint2D(inputPoint.getHomX(), inputPoint.getHomY(), inputPoint.getHomW()), expectedOutputPoint);

            inputPoints.add(inputPoint);
            if (random.nextInt(PERCENT) < PERCENTAGE_OUTLIER) {
                outputPoints.add(createOutlier(random, expectedOutputPoint));
                outliers.add(i);
            } else {
                outputPoints.add(expectedOutputPoint);
            }
        }

        return new TestData(rotation, inputPoints, outputPoints, outliers);
    }

    /**
     * Creates an outlier point far away from provided expected point, at a random direction.
     *
     * @param random        random generator.
     * @param expectedPoint true output point.
     * @return outlier point.
     */
    private static Point2D createOutlier(final Random random, final Point2D expectedPoint) {
        final var angle = uniform(random, -Math.PI, Math.PI);
        final var distance = uniform(random, MIN_OUTLIER_DISTANCE, 2.0 * MIN_OUTLIER_DISTANCE);
        return new HomogeneousPoint2D(expectedPoint.getInhomX() + distance * Math.cos(angle),
                expectedPoint.getInhomY() + distance * Math.sin(angle), 1.0);
    }

    /**
     * Asserts that estimated rotation matches expected one.
     *
     * @param expected  expected rotation.
     * @param estimated estimated rotation.
     */
    private static void assertRotation(final Rotation2D expected, final Rotation2D estimated) {
        final var angleDiff = estimated.getTheta() - expected.getTheta();
        assertEquals(0.0, Math.atan2(Math.sin(angleDiff), Math.cos(angleDiff)), ERROR);
    }

    /**
     * Asserts that two lists of coordinates are equal up to round-off, since refinement may
     * normalize the homogeneous representation of provided points.
     *
     * @param expected expected coordinates.
     * @param actual   actual coordinates.
     */
    private static void assertSameParams(final List<List<Double>> expected, final List<List<Double>> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            for (var j = 0; j < expected.get(i).size(); j++) {
                assertEquals(expected.get(i).get(j), actual.get(i).get(j), ERROR);
            }
        }
    }

    /**
     * Copies the parameters of provided points, so that they can be compared
     * after estimation.
     *
     * @param points points to be copied.
     * @return list containing the parameters of each point.
     */
    private static List<List<Double>> toParams(final List<Point2D> points) {
        final var result = new ArrayList<List<Double>>(points.size());
        for (final var point : points) {
            result.add(List.of(point.getInhomX(), point.getInhomY()));
        }
        return result;
    }

    /**
     * Generates a uniformly distributed random value.
     *
     * @param random random generator.
     * @param min    minimum value (inclusive).
     * @param max    maximum value (exclusive).
     * @return random value.
     */
    private static double uniform(final Random random, final double min, final double max) {
        return min + (max - min) * random.nextDouble();
    }

    /**
     * Randomly generated data for estimation tests.
     *
     * @param rotation     true rotation.
     * @param inputPoints     input points.
     * @param outputPoints    output points (true rotated points for inliers).
     * @param outliers     indices of the correspondences that are outliers.
     */
    private record TestData(Rotation2D rotation, List<Point2D> inputPoints,
                            List<Point2D> outputPoints, Set<Integer> outliers) {

        /**
         * Constructor making defensive copies of collections.
         *
         * @param rotation     true rotation.
         * @param inputPoints     input points.
         * @param outputPoints    output points.
         * @param outliers     indices of outliers.
         */
        private TestData {
            inputPoints = List.copyOf(inputPoints);
            outputPoints = List.copyOf(outputPoints);
            outliers = Set.copyOf(outliers);
        }
    }
}
