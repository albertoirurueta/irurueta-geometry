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

import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link PROSACPointCorrespondenceRotation3DRobustEstimator}.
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
class PROSACPointCorrespondenceRotation3DRobustEstimatorTest implements Rotation3DRobustEstimatorListener {

    /**
     * Seed for the random generator used in randomized tests.
     */
    /**
     * Checks that every setter and the estimation method throw a
     * LockedException while provided estimator is estimating.
     *
     * @param estimator estimator being checked.
     */
    private static final long SEED = 7405L;

    /**
     * Seed provided to estimators to obtain reproducible results.
     */
    private static final long ROBUST_SEED = 1234L;

    // seed of the random generator used to create deterministic data
    private static final long DATA_SEED = 4321L;

    // number of different seeds tried to check that the seed reaches the sampler
    private static final int SEED_VARIATIONS = 5;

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
    public void onEstimateStart(final Rotation3DRobustEstimator estimator) {
        estimateStart++;
        checkLocked((PROSACPointCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation end events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final Rotation3DRobustEstimator estimator) {
        estimateEnd++;
        checkLocked((PROSACPointCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation iteration events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(final Rotation3DRobustEstimator estimator, final int iteration) {
        estimateNextIteration++;
        checkLocked((PROSACPointCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Counts estimation progress events and checks that estimator is locked.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(final Rotation3DRobustEstimator estimator, final float progress) {
        estimateProgressChange++;
        checkLocked((PROSACPointCorrespondenceRotation3DRobustEstimator) estimator);
    }

    /**
     * Checks that constants have their expected values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(2, PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(PointCorrespondenceRotation3DEstimator.MINIMUM_SIZE, PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE);
        assertEquals(0.05f, PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.0f, PointCorrespondenceRotation3DRobustEstimator.MIN_PROGRESS_DELTA, 0.0f);
        assertEquals(1.0f, PointCorrespondenceRotation3DRobustEstimator.MAX_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(0.0, PointCorrespondenceRotation3DRobustEstimator.MIN_CONFIDENCE, 0.0);
        assertEquals(1.0, PointCorrespondenceRotation3DRobustEstimator.MAX_CONFIDENCE, 0.0);
        assertEquals(1, PointCorrespondenceRotation3DRobustEstimator.MIN_ITERATIONS);
        assertTrue(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(RobustEstimatorMethod.PROMEDS, PointCorrespondenceRotation3DRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertEquals(1.0, PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(0.0, PROSACPointCorrespondenceRotation3DRobustEstimator.MIN_THRESHOLD, 0.0);
        assertFalse(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_INLIERS);
        assertFalse(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_COMPUTE_AND_KEEP_RESIDUALS);
    }

    /**
     * Checks that constructor with no arguments creates an estimator where default values are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenNoArguments_setsExpectedValues() {

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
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

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listener creates an estimator where listener is set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(this);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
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

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(this, inputPoints, outputPoints);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with qualityScores creates an estimator where quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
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
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that constructor with listenerAndQualityScores creates an estimator where listener and quality scores are set
     * and the remaining settings have their default values.
     */
    @Test
    void constructor_whenListenerAndQualityScores_setsExpectedValues() {
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(this, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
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
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];

        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(this, inputPoints, outputPoints, qualityScores);

        assertEquals(PROSACPointCorrespondenceRotation3DRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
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
        assertEquals(PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE, estimator.getMinimumPoints());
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
        final var emptyPoints = new ArrayList<Point3D>();

        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(points, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, emptyPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, points, emptyPoints));
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(emptyPoints, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(points, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, emptyPoints, emptyPoints, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, points, emptyPoints, qualityScores));
    }

    /**
     * Checks that constructors with quality scores shorter than the minimum
     * size throw an IllegalArgumentException.
     */
    @Test
    void constructor_whenQualityScoresTooShort_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var shortScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE - 1];

        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(points, points, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, shortScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACPointCorrespondenceRotation3DRobustEstimator(this, points, points, shortScores));
    }

    /**
     * Checks that a valid threshold is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        estimator.setThreshold(VALID_THRESHOLD);

        assertEquals(VALID_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that setting a non-positive threshold throws an
     * IllegalArgumentException.
     */
    @Test
    void setThreshold_whenNotPositive_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that listener is stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        estimator.setProgressDelta(VALID_PROGRESS_DELTA);

        assertEquals(VALID_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
    }

    /**
     * Checks that a progress delta out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        estimator.setConfidence(VALID_CONFIDENCE);

        assertEquals(VALID_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a confidence out of range throws an
     * IllegalArgumentException.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        estimator.setMaxIterations(VALID_MAX_ITERATIONS);

        assertEquals(VALID_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a maximum number of iterations smaller than the minimum
     * throws an IllegalArgumentException.
     */
    @Test
    void setMaxIterations_whenLessThanMinimum_throwsIllegalArgumentException() {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that valid lists of points are stored.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void setPoints_whenValid_updatesPoints() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();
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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();
        final var points = createPoints();
        final var emptyPoints = new ArrayList<Point3D>();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);
        final var qualityScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE];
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
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();
        final var shortScores = new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE - 1];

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
        inputPoints.add(new HomogeneousPoint3D());
        final var outputPoints = createPoints();
        outputPoints.add(new HomogeneousPoint3D());
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(inputPoints, outputPoints);

        estimator.setQualityScores(new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE]);

        assertFalse(estimator.isReady());
    }

    /**
     * Checks that estimating without input data throws a NotReadyException.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks that, without refinement, the estimated rotation matches
     * the true one despite the outliers, and that every outlier is
     * discarded and inliers and residuals are kept.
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

    /**
     * Resets counters of listener events.
     */
    @Test
    void setSeed_whenValueProvided_updatesValue() throws LockedException {
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());

        // set new value
        estimator.setSeed(ROBUST_SEED);

        assertEquals(ROBUST_SEED, estimator.getSeed());

        // restore unseeded sampling
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that two estimators with the same seed and data, and consecutive estimations of
     * the same estimator, return exactly the same result.
     *
     * @throws Exception if estimation fails.
     */
    @Test
    void estimate_whenSeeded_returnsSameResult() throws Exception {
        final var estimator1 = createEstimator(createNoisyData());
        estimator1.setComputeAndKeepInliersEnabled(true);
        estimator1.setSeed(ROBUST_SEED);
        final var estimator2 = createEstimator(createNoisyData());
        estimator2.setComputeAndKeepInliersEnabled(true);
        estimator2.setSeed(ROBUST_SEED);

        assertEquals(ROBUST_SEED, estimator1.getSeed());

        final var result1 = estimator1.estimate();
        final var inliers1 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result2 = estimator1.estimate();
        final var inliers2 = (BitSet) estimator1.getInliersData().getInliers().clone();
        final var result3 = estimator2.estimate();
        final var inliers3 = (BitSet) estimator2.getInliersData().getInliers().clone();

        final var buffer1 = result1.asInhomogeneousMatrix().getBuffer();
        assertArrayEquals(buffer1, result2.asInhomogeneousMatrix().getBuffer(), 0.0);
        assertArrayEquals(buffer1, result3.asInhomogeneousMatrix().getBuffer(), 0.0);
        assertEquals(inliers1, inliers2);
        assertEquals(inliers1, inliers3);

        // without refinement the result depends on the sampled subsets, so a seed that is not forwarded to the
        // sampler would be detected
        final var unrefinedEstimator = createEstimator(createNoisyData());
        unrefinedEstimator.setResultRefined(false);
        unrefinedEstimator.setSeed(ROBUST_SEED);
        final var unrefinedBuffer = unrefinedEstimator.estimate().asInhomogeneousMatrix().getBuffer();

        var anyDifferent = false;
        for (var k = 1; k <= SEED_VARIATIONS; k++) {
            final var otherEstimator = createEstimator(createNoisyData());
            otherEstimator.setResultRefined(false);
            otherEstimator.setSeed(ROBUST_SEED + k);
            if (!Arrays.equals(unrefinedBuffer, otherEstimator.estimate().asInhomogeneousMatrix().getBuffer())) {
                anyDifferent = true;
                break;
            }
        }
        assertTrue(anyDifferent);
    }

    /**
     * Generates deterministic data whose inliers carry small noise and whose samples are normalized.
     *
     * @return generated data.
     */
    private static TestData createNoisyData() {
        final var data = generateData(new Random(SEED));
        final var inputs = new ArrayList<>(data.inputPoints());
        final var outputs = new ArrayList<>(data.outputPoints());
        // noise larger than usual, otherwise the estimation always stops at the first (deterministic) subset
        perturbAndNormalize(inputs, outputs, STOP_THRESHOLD / 3.0, new Random(DATA_SEED));
        return new TestData(data.rotation(), inputs, outputs, data.outliers());
    }

    /**
     * Adds small Gaussian noise to the output points (so inliers are not exact and different sample subsets give
     * different solutions) and normalizes all points, because refiners normalize samples in place and otherwise
     * consecutive estimations would see differently scaled samples.
     *
     * @param inputs  input points.
     * @param outputs output points.
     * @param std     standard deviation of the noise.
     * @param random  random generator used for the noise.
     */
    private static void perturbAndNormalize(final List<Point3D> inputs, final List<Point3D> outputs,
                                            final double std, final Random random) {
        final var noise = new GaussianRandomizer(random, 0.0, std);
        for (var i = 0; i < outputs.size(); i++) {
            final var point = outputs.get(i);
            final var w = point.getHomW();
            outputs.set(i, new HomogeneousPoint3D(point.getHomX() + noise.nextDouble() * w,
                    point.getHomY() + noise.nextDouble() * w, point.getHomZ() + noise.nextDouble() * w, w));
        }
        for (final var point : inputs) {
            point.normalize();
        }
        for (final var point : outputs) {
            point.normalize();
        }
    }

    private void reset() {
        estimateStart = 0;
        estimateEnd = 0;
        estimateNextIteration = 0;
        estimateProgressChange = 0;
    }

    /**
     * Checks that the seed is null by default, can be set and can be restored to null.
     *
     * @throws LockedException if estimator is locked.
     */
    private void checkLocked(final PROSACPointCorrespondenceRotation3DRobustEstimator estimator) {
        assertTrue(estimator.isLocked());
        final var points = createPoints();
        assertThrows(LockedException.class, () -> estimator.setThreshold(VALID_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setListener(this));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(VALID_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setConfidence(VALID_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(VALID_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPoints(points, points));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepInliersEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setComputeAndKeepResidualsEnabled(true));
        assertThrows(LockedException.class,
                () -> estimator.setQualityScores(new double[PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE]));
        assertThrows(LockedException.class, estimator::estimate);
    }

    /**
     * Creates an estimator for provided data.
     *
     * @param data data to estimate a rotation from.
     * @return estimator ready to start the estimation.
     */
    private static PROSACPointCorrespondenceRotation3DRobustEstimator createEstimator(final TestData data) throws LockedException {
        final var qualityScores = new double[NUM_POINTS];
        for (var i = 0; i < NUM_POINTS; i++) {
            // quality scores are unrelated to inliers/outliers, so that
            // estimation must rely on residuals to discard outliers
            qualityScores[i] = 1.0 + (i % PERCENTAGE_OUTLIER);
        }
        final var estimator = new PROSACPointCorrespondenceRotation3DRobustEstimator(data.inputPoints(), data.outputPoints(), qualityScores);
        estimator.setThreshold(STOP_THRESHOLD);
        return estimator;
    }

    /**
     * Creates a list containing the minimum number of (empty) points.
     *
     * @return list of points.
     */
    private static List<Point3D> createPoints() {
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < PointCorrespondenceRotation3DRobustEstimator.MINIMUM_SIZE; i++) {
            points.add(new HomogeneousPoint3D());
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
        final var axis = randomUnitVector(random);
        final var rotation = new MatrixRotation3D(axis[0], axis[1], axis[2], uniform(random, -Math.PI, Math.PI));

        final var inputPoints = new ArrayList<Point3D>(NUM_POINTS);
        final var outputPoints = new ArrayList<Point3D>(NUM_POINTS);
        final var outliers = new HashSet<Integer>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var inputPoint = new HomogeneousPoint3D(uniform(random, MIN_COORDINATE, MAX_COORDINATE), uniform(random, MIN_COORDINATE, MAX_COORDINATE),
                    uniform(random, MIN_COORDINATE, MAX_COORDINATE), 1.0);
            final var expectedOutputPoint = new HomogeneousPoint3D();
            // a copy is rotated, since rotation normalizes input point
            rotation.rotate(new HomogeneousPoint3D(inputPoint.getHomX(), inputPoint.getHomY(), inputPoint.getHomZ(),
                    inputPoint.getHomW()), expectedOutputPoint);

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
    private static Point3D createOutlier(final Random random, final Point3D expectedPoint) {
        final var direction = randomUnitVector(random);
        final var distance = uniform(random, MIN_OUTLIER_DISTANCE, 2.0 * MIN_OUTLIER_DISTANCE);
        return new HomogeneousPoint3D(expectedPoint.getInhomX() + distance * direction[0],
                expectedPoint.getInhomY() + distance * direction[1],
                expectedPoint.getInhomZ() + distance * direction[2], 1.0);
    }

    /**
     * Asserts that estimated rotation matches expected one.
     *
     * @param expected  expected rotation.
     * @param estimated estimated rotation.
     */
    private static void assertRotation(final Rotation3D expected, final Rotation3D estimated) {
        final var expectedMatrix = expected.asInhomogeneousMatrix();
        final var estimatedMatrix = estimated.asInhomogeneousMatrix();
        for (var i = 0; i < 3; i++) {
            for (var j = 0; j < 3; j++) {
                assertEquals(expectedMatrix.getElementAt(i, j), estimatedMatrix.getElementAt(i, j), ERROR);
            }
        }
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
    private static List<List<Double>> toParams(final List<Point3D> points) {
        final var result = new ArrayList<List<Double>>(points.size());
        for (final var point : points) {
            result.add(List.of(point.getInhomX(), point.getInhomY(), point.getInhomZ()));
        }
        return result;
    }

    /**
     * Generates a random unit vector.
     *
     * @param random random generator.
     * @return random unit vector.
     */
    private static double[] randomUnitVector(final Random random) {
        final var z = uniform(random, -1.0, 1.0);
        final var phi = uniform(random, -Math.PI, Math.PI);
        final var r = Math.sqrt(1.0 - z * z);
        return new double[]{r * Math.cos(phi), r * Math.sin(phi), z};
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
    private record TestData(Rotation3D rotation, List<Point3D> inputPoints,
                            List<Point3D> outputPoints, Set<Integer> outliers) {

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
